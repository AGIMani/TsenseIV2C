"""Install the verified Linux runtime from TsenseIRetarget main, without its source tree."""
import argparse
import ctypes as ct
import fcntl
import hashlib
import math
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SDK = ROOT / 'vendor/tsensei-retarget'
UPSTREAM = 'https://github.com/AGIMani/TsenseIRetarget.git'
LIB = Path('lib/libtsensei_retarget.so')
# Recognize verified installations made before the automatic updater.
LEGACY = {
    '8016c9f0078b4f620f3a6c54ce82bf211736f18af9022036822e36dd4f7f0e15': '335de1b925210b9859addf6f392eab6174a2ac79',
    'c43c71aaa567bdb14052944280d79b5c1319270949aa3e5681c453429fdf316c': '370ad3f',
    '6682316022ace9ff20635b7f4667b8a88a0ee225da6ee6bcc37fe0c0129e78f3': 'legacy',
    '1afac6ef722e76a9c85571ea9dafb2055c234ba8c2bd0f8f71ddbc6d8599cc59': 'legacy',
    '6e5ed0668e1ce47931e3d01ce025ec073aac916290eee61a37304eb59a54e713': 'legacy',
}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify(folder):
    manifest = folder / 'SHA256SUMS'
    checksum = digest(manifest)
    marker = folder / '.revision'
    if marker.is_file():
        revision, expected = marker.read_text().split()
        if checksum != expected:
            raise ValueError('modified SDK manifest')
    else:
        revision = LEGACY.get(checksum)
        if not revision:
            raise ValueError('unknown SDK installation')
    if folder.is_symlink():
        raise ValueError('unexpected SDK directory link')
    files = set()
    for row in manifest.read_text().splitlines():
        expected, name = row.split(maxsplit=1)
        path = folder / name
        if not path.resolve().is_relative_to(folder.resolve()) or path.is_symlink() or digest(path) != expected:
            raise ValueError(f'SDK checksum mismatch: {name}')
        files.add(path)
    library = folder / LIB
    if (not library.is_symlink() or library.resolve() not in files or
            not re.fullmatch(r'libtsensei_retarget\.so\.1\.\d+\.\d+', library.resolve().name)):
        raise ValueError('missing or incompatible TsenseIRetarget ABI')
    for link in (library, library.with_suffix('.so.1')):
        if not link.is_symlink() or link.resolve() != library.resolve() or '/' in os.readlink(link):
            raise ValueError(f'invalid SDK link: {link}')
    return revision


def git(*args, timeout=90):
    return subprocess.check_output(
        ['git', *args], text=True, timeout=timeout,
        env=dict(os.environ, GIT_TERMINAL_PROMPT='0')).strip()


def stage(source, target, revision):
    # main also contains calibration pages, samples and source. Export only
    # checksummed SDK runtime files and the two relative SONAME links.
    rows = []
    for row in (source / 'SHA256SUMS').read_text().splitlines():
        _, name = row.split(maxsplit=1)
        path = Path(name)
        if path.is_absolute() or '..' in path.parts:
            raise ValueError('invalid SDK manifest path')
        if path.parts[0] not in ('include', 'lib', 'licenses', 'README.md'):
            continue
        if (source / path).is_symlink():
            raise ValueError(f'unexpected SDK file link: {path}')
        (target / path).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source / path, target / path)
        rows.append(row)
    for path in (LIB, LIB.with_suffix('.so.1')):
        (target / path).symlink_to(os.readlink(source / path))
    manifest = target / 'SHA256SUMS'
    manifest.write_text('\n'.join(rows) + '\n')
    (target / '.revision').write_text(f'{revision} {digest(manifest)}\n')
    verify(target)
    # Isolate loader errors and native crashes from the updater.
    subprocess.run([sys.executable, __file__, '--probe', target], check=True, timeout=30)


def probe(folder):
    lib = ct.CDLL(str(folder / LIB))
    for symbol in ('tsr_reload_calibration', 'tsr_reset', 'tsr_joint_name', 'tsr_last_error'):
        getattr(lib, symbol)
    model = ROOT / 'assets/hands/A3.2_v1.2'
    for index, side in enumerate(('left', 'right')):
        handle = ct.c_void_p()
        calibration = 'robot_keypoints_21_right.yaml' if index else 'robot_keypoints_21.yaml'
        if lib.tsr_create_urdf(index, os.fsencode(model / 'urdf' / (side + '.urdf')),
                               os.fsencode(model / calibration), ct.byref(handle)):
            raise ValueError(f'{side}: SDK could not load URDF and calibration')
        try:
            points = (ROOT / f'assets/retarget/{side}_fist.xyz').read_text().split()
            xyz = (ct.c_double * 63)(*map(float, points))
            angles = (ct.c_double * 20)(*([math.nan] * 20))
            if (lib.tsr_joint_count(handle) != 20 or lib.tsr_set_pinch_enabled(handle, 1)
                    or lib.tsr_solve(handle, 0, xyz, ct.c_size_t(63), angles, ct.c_size_t(20))
                    or not all(map(math.isfinite, angles))):
                raise ValueError(f'{side}: SDK solve failed')
        finally:
            lib.tsr_destroy(handle)


def update(source, installed):
    with tempfile.TemporaryDirectory(prefix='.retarget-install.', dir=SDK.parent) as work:
        work = Path(work)
        if source:
            revision = verify(source) if (source / '.revision').exists() else 'offline'
        else:
            head = git('ls-remote', '--exit-code', UPSTREAM, 'refs/heads/main', timeout=10).split()[0]
            if installed == head:
                return installed
            source = work / 'upstream'
            git('clone', '--quiet', '--depth=1', '--branch=main', '--no-tags',
                '--filter=blob:none', '--no-checkout', UPSTREAM, source)
            git('-C', source, 'checkout', 'HEAD', '--', 'lib', 'include', 'licenses', 'README.md', 'SHA256SUMS')
            revision = git('-C', source, 'rev-parse', 'HEAD')
        target = work / 'sdk'
        target.mkdir()
        stage(source, target, revision)
        if installed:
            backup = Path(tempfile.mkdtemp(prefix='.retarget-install.previous.', dir=SDK.parent)) / 'sdk'
            SDK.rename(backup)
            print(f'Previous SDK moved to {backup}')
        try:
            target.rename(SDK)
        except BaseException:
            if installed:
                backup.rename(SDK)
            raise
        return revision


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    choice = parser.add_mutually_exclusive_group()
    choice.add_argument('--check', action='store_true', help='verify installed files offline')
    choice.add_argument('--probe', type=Path, help=argparse.SUPPRESS)
    choice.add_argument('source', nargs='?', type=Path, help='offline SDK directory')
    args = parser.parse_args()
    if platform.system() != 'Linux' or platform.machine() != 'x86_64':
        raise SystemExit('TsenseIRetarget requires Linux x86_64')
    if args.probe:
        return probe(args.probe)
    SDK.parent.mkdir(parents=True, exist_ok=True)
    with (SDK.parent / '.retarget-install.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        installed = verify(SDK) if SDK.exists() or SDK.is_symlink() else None
        if args.check:
            if not installed:
                raise ValueError('missing SDK')
        else:
            try:
                installed = update(args.source, installed)
            except (OSError, ValueError, subprocess.SubprocessError) as exc:
                if args.source:
                    raise
                if not installed:
                    fallback = os.environ.get('HAND_RETARGET_FALLBACK')
                    if not fallback:
                        raise
                    installed = update(Path(fallback), None)
                print(f'Cannot update main ({exc}). Using verified local SDK.', file=sys.stderr)
        print(f'TsenseIRetarget {(SDK / LIB).resolve().name} ({installed}) verified: {SDK}')


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        sys.exit(f'Retarget installation failed: {exc}. Check Git access or provide a local SDK directory.')
