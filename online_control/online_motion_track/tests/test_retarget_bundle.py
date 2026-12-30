"""Offline install and upgrade checks using only files shipped by V2C."""
from pathlib import Path
import shutil
import subprocess
import sys
import zipfile

ROOT = Path(__file__).resolve().parents[3]


def test_retarget_bundle(tmp_path):
    scripts = tmp_path / "scripts"
    scripts.mkdir()
    installer = scripts / "install_retarget_sdk.py"
    shutil.copyfile(ROOT / "scripts" / installer.name, installer)
    (tmp_path / "assets").symlink_to(ROOT / "assets", target_is_directory=True)
    packages = tmp_path / "vendor/sdk-packages"
    packages.mkdir(parents=True)
    package, = (ROOT / "vendor/sdk-packages").glob("retarget-runtime-*.zip")
    archive = packages / package.name
    shutil.copyfile(package, archive)
    with zipfile.ZipFile(archive) as bundle:
        for name in bundle.namelist():
            assert name in ("SHA256SUMS", "include/tsensei_retarget.h") or (
                Path(name).parent == Path("lib") and ".so" in name) or (
                Path(name).parent == Path("licenses") and name.endswith(".txt"))

    def install(*args, check=True):
        return subprocess.run([sys.executable, installer, *args], check=check,
                              env={"HOME": str(tmp_path), "PATH": "", "OPENBLAS_NUM_THREADS": "1"},
                              text=True, capture_output=True, timeout=45)

    sdk = tmp_path / "vendor/tsensei-retarget"
    install()
    install("--check")
    library = sdk / "lib/libtsensei_retarget.so"
    assert library.is_symlink() and library.resolve().is_file()
    inode = library.stat().st_ino
    install()
    assert library.stat().st_ino == inode

    marker = sdk / ".revision"
    revision, checksum = marker.read_text().split()
    marker.write_text(f"previous {checksum}\n")
    archive.write_bytes(b"truncated")
    failed = install(check=False)
    assert failed.returncode != 0 and "package checksum mismatch" in failed.stderr
    assert library.stat().st_ino == inode and marker.read_text().startswith("previous ")
    shutil.copyfile(package, archive)
    install()
    assert marker.read_text().split()[0] == revision
    assert list(sdk.parent.glob(".retarget-install.previous.*/sdk/.revision"))
