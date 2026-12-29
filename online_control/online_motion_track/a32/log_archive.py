"""Compress only closed web tracking files, outside the SDK and writer threads."""
from concurrent.futures import ThreadPoolExecutor
import gzip
import json
import logging
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

_jobs = ThreadPoolExecutor(max_workers=1, thread_name_prefix="control-archive")
_BLOCK = 1024 * 1024


def schedule(paths):
    # Serialize even if several browser sessions disconnect together.
    _jobs.submit(_run, paths)


def _run(paths):
    for path in paths:
        try:
            subprocess.run([sys.executable, "-I", str(Path(__file__).resolve()), str(path)],
                           check=True, stdin=subprocess.DEVNULL)
        except (OSError, subprocess.SubprocessError):
            logging.exception("Cannot archive control log %s, keeping JSONL", path)


def _verify(source, compressed):
    with source.open("rb") as old, gzip.open(compressed, "rb") as new:
        while True:
            block = old.read(_BLOCK)
            if new.read(_BLOCK) != block:
                raise ValueError("Control archive does not match the original")
            if not block:
                break


def compress_closed(path):
    """Publish without overwriting. Only unlink an unchanged, verified source."""
    dest = path.with_suffix(".jsonl.gz")
    if path.is_symlink() or path.suffix != ".jsonl" or dest.exists() or dest.with_suffix(".gz.idx").exists():
        raise ValueError("Unexpected source or existing archive")
    original = path.stat()
    with tempfile.TemporaryDirectory(dir=path.parent, prefix=".compress-") as directory:
        temp = Path(directory) / dest.name
        with path.open("rb") as source, temp.open("xb") as output:
            with gzip.GzipFile(filename="", mode="wb", fileobj=output, compresslevel=1) as archive:
                shutil.copyfileobj(source, archive, _BLOCK)
            os.fchmod(output.fileno(), original.st_mode & 0o777)
            output.flush()
            os.fsync(output.fileno())
            # Small optional index so the viewer needn't inflate every file to
            # find its end time. No events or private metadata in this index.
            source.seek(max(0, original.st_size - 2 * _BLOCK))
            last = json.loads(source.read().splitlines()[-1])
        _verify(path, temp)
        current = path.stat()
        if (original.st_ino, original.st_size, original.st_mtime_ns) != (current.st_ino, current.st_size, current.st_mtime_ns):
            raise ValueError("Source changed during compression")
        index = Path(directory) / (dest.name + ".idx")
        index.write_text(json.dumps({"size": temp.stat().st_size, "tail": {
            key: last[key] for key in ("type", "t", "duration_s") if key in last}}), encoding="utf8")
        os.link(temp, dest)
        os.link(index, dest.with_suffix(".gz.idx"))
        parent = os.open(path.parent, os.O_DIRECTORY)
        try:
            os.fsync(parent)
            path.unlink()
            os.fsync(parent)
        finally:
            os.close(parent)
    return dest


if __name__ == "__main__":
    os.nice(19)
    compress_closed(Path(sys.argv[1]))
