"""Read-only Wuji SDK owner. One private Linux socket for both hands."""
import json
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time

from .wuji_sdk_source import SkeletonStore, acquire


def _child(channel):
    config = json.loads(channel.recv(65536))
    stop, changed = threading.Event(), threading.Event()
    store = SkeletonStore(time.perf_counter, on_change=changed.set)

    def watch_parent():
        try:
            channel.recv(1)  # EOF on stop or parent exit
        except OSError:
            pass
        finally:
            stop.set()
            changed.set()

    def capture():
        try:
            acquire(store, stop, **config)
        except Exception as exc:
            store.clear("sdk_error", str(exc), invalidate=True)
        finally:
            changed.set()

    threading.Thread(target=watch_parent, daemon=True).start()
    thread = threading.Thread(target=capture, name="wuji-sdk")
    thread.start()
    try:
        while not stop.is_set():
            changed.wait()
            changed.clear()
            done = not thread.is_alive()
            with store.lock:
                # Frames are replaced, never mutated. Coalesce callbacks while sending.
                packet = dict(frames=store.frames.copy(), state=store.state, error=store.error,
                              sides=list(store.sides), generation=store.generation,
                              epoch=store.source_epoch, errors=store.errors)
            channel.send(json.dumps(packet, separators=(',', ':'), allow_nan=False).encode())
            if done:
                return
    except (BrokenPipeError, ConnectionResetError):
        pass
    finally:
        stop.set()
        thread.join()


def _run_once(store, stop, config):
    parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with parent, child:
        with store.lock:
            generation, epoch = store.generation, store.source_epoch
        process = subprocess.Popen(
            [sys.executable, '-u', '-m', __name__, str(child.fileno())],
            cwd=Path(__file__).resolve().parents[2], pass_fds=(child.fileno(),),
            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL)
        child.close()
        try:
            parent.send(json.dumps(config).encode())
            parent.settimeout(.05)
            while not stop.is_set():
                try:
                    raw = parent.recv(65536)
                except socket.timeout:
                    continue
                if not raw:
                    raise EOFError("Wuji 采集进程已退出，正在重连")
                packet = json.loads(raw)
                with store.lock:
                    if stop.is_set():
                        break
                    store.process_pid = process.pid
                    store.generation = generation + packet['generation']
                    store.source_epoch = epoch + packet['epoch']
                    store.state, store.error = packet['state'], packet['error']
                    store.errors = packet['errors']
                    store.sides = set(packet['sides'])
                    # Linux perf_counter uses the same monotonic clock in both
                    # processes. IPC delay must count towards the stale limit.
                    store.frames = packet['frames']
                store.changed()
                if packet['state'] in ('sdk_error', 'disconnect_error'):
                    return
        finally:
            try:
                parent.shutdown(socket.SHUT_WR)
            except OSError:
                pass
            try:
                process.wait(timeout=2.)
            except subprocess.TimeoutExpired:
                process.terminate()
                try:
                    process.wait(timeout=.5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            with store.lock:
                store.process_pid = None


def acquire_isolated(store, stop, address, serial, **options):
    while not stop.is_set():
        try:
            _run_once(store, stop, dict(address=address, serial=serial, **options))
            break
        except (OSError, EOFError, ValueError) as exc:
            if not stop.is_set():
                store.clear('disconnected', str(exc), invalidate=True)
                stop.wait(1.)
    if stop.is_set():
        store.clear('stopped', invalidate=True)


if __name__ == '__main__':
    with socket.socket(fileno=int(sys.argv[1])) as channel:
        _child(channel)
