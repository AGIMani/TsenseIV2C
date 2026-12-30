"""A browser session does not own the process-wide Manus SDK."""
from pathlib import Path
import sys
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT), str(ROOT / "src")]
from online_control.online_motion_track.main import Application


def test_reopen_reuses_last_frame_without_releasing_sdk(tmp_path, monkeypatch):
    app = Application(tmp_path)
    relay = app.manus
    client = relay.client
    close = Mock()
    monkeypatch.setattr(client, "close", close)

    def snapshot(side):
        return dict(revision=client.revision, hand={"side": side}, raw_manus={"sequence": client.revision},
                    connected=True, tracking=True, source_metadata={"raw_manus": {"sequence": client.revision}})

    monkeypatch.setattr(client, "latest", snapshot)
    try:
        for token in ("first", "second", "third"):
            relay.create(token, "left")
            old = relay.latest(token)
            assert old["tracking"] and old["hand"] == {"side": "left"}
            assert old["raw_manus"]["sequence"] == client.revision
            client.revision += 1
            assert relay.latest(token)["hand"] == {"side": "left"}
            relay.close(token)
            close.assert_not_called()
    finally:
        app.close()
    close.assert_called_once_with()
