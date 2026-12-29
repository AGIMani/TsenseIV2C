"""Closed-file compression and viewer interoperability. No hardware required."""
import gzip
import json
from pathlib import Path
import sys
import threading

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "src")]
from online_control.online_motion_track.a32 import log_archive
from utils import control_log_catalog as catalog
from utils import control_session_recorder as recorder
from a32_driver.recording import A32SessionRecorder


@pytest.mark.parametrize("flat", [False, True])
def test_archive_roundtrip_and_catalog(tmp_path, monkeypatch, flat):
    monkeypatch.setattr(catalog, "control_log_parent", lambda: tmp_path)
    directory = tmp_path if flat else tmp_path / "A32"
    recording = A32SessionRecorder(output_dir=directory)
    captured = []
    recording.writer.on_closed = captured.extend
    path = recording.start(metadata={"hand_name": "样机"})
    recording.writer._record("extra", unknown=[None, 1.234567890123456, "数据"])
    assert not captured
    recording.stop()
    assert captured == [path]
    raw = path.read_bytes()
    log_archive.schedule(captured)
    log_archive._jobs.submit(lambda: None).result(timeout=10)
    assert not path.exists()
    name, data = recording.read_download()
    assert name == path.name + ".gz" and gzip.decompress(data) == raw
    compressed = directory / name
    assert catalog.control_log_file("A32", name) == compressed
    assert catalog.control_log_file("A32", "../" + name) is None
    assert catalog.control_log_file("V2", name) is None
    assert catalog.control_log_file("A32", name + ".idx") is None
    listing = catalog.control_log_catalog("A32")
    assert listing["files"] == [{"name": name, "bytes": len(data)}]
    assert listing["records"][0]["parts"][0]["closed"]
    compressed.with_suffix(".gz.idx").unlink()
    assert catalog.control_log_catalog("A32") == listing


def test_writer_rotates_and_schedules_without_waiting_for_compression(tmp_path, monkeypatch):
    monkeypatch.setattr(recorder, "LOG_PART_BYTES", 4096)
    entered, release = threading.Event(), threading.Event()
    paths = []

    def delayed(files):
        paths.extend(files)
        entered.set()
        release.wait(5)

    monkeypatch.setattr(log_archive, "_run", delayed)
    writer = recorder.ControlSessionRecorder()
    writer.on_closed = log_archive.schedule
    writer.start(output_dir=tmp_path)
    for i in range(20):
        writer._record("sample", index=i, data="x" * 1400)
    try:
        writer.stop()
        assert entered.wait(2) and len(paths) > 1
        rows = [json.loads(line) for path in paths for line in path.read_bytes().splitlines()]
        assert [r["index"] for r in rows if r["type"] == "sample"] == list(range(20))
        assert rows[-1]["type"] == "session_end"
    finally:
        release.set()


def test_archive_preserves_original_on_verification_failure_or_conflict(tmp_path, monkeypatch):
    path = tmp_path / "hand_control_fallback.jsonl"
    data = b'{"type":"session_end","t":1}\n'
    path.write_bytes(data)

    def fail(*args):
        raise OSError("verification failed")

    monkeypatch.setattr(log_archive, "_verify", fail)
    with pytest.raises(OSError):
        log_archive.compress_closed(path)
    assert path.read_bytes() == data and list(tmp_path.iterdir()) == [path]
    dest = path.with_suffix(".jsonl.gz")
    dest.write_bytes(b"existing")
    with pytest.raises(ValueError):
        log_archive.compress_closed(path)
    assert path.read_bytes() == data and dest.read_bytes() == b"existing"


def test_web_session_only_compresses_its_own_completed_sdk_log(tmp_path, monkeypatch):
    from online_control.online_motion_track import main
    from online_control.online_motion_track.a32 import session as session_module
    from run_manus_browser_fixture import simulated_control

    monkeypatch.setattr(session_module, "A32Control", simulated_control)
    monkeypatch.setattr(main, "a32_control_available", lambda: True)
    old = tmp_path / "hand_control_previous.jsonl"
    old.write_bytes(b"historical log")
    app = main.Application(log_dir=tmp_path)
    try:
        token = app.create({"recording": False})["session"]
        session = app.sessions[token]
        session.command("connect", {"transport": "usb"})
        path = session.control.recorder.writer.path
        assert path.is_file() and not path.with_suffix(".jsonl.gz").exists()
        session.command("disconnect", {})
        log_archive._jobs.submit(lambda: None).result(timeout=10)
        assert not path.exists() and old.read_bytes() == b"historical log"
        with gzip.open(path.with_suffix(".jsonl.gz")) as stream:
            rows = [json.loads(line) for line in stream]
        assert rows[0]["metadata"]["platform"] == "motion_track"
        assert rows[-1]["type"] == "session_end" and not rows[-1]["dropped_events"]
    finally:
        app.close()
