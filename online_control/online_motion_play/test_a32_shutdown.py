"""Closed sessions must not retain native bindings until interpreter teardown."""
import pytest

from server import Bridge
from a32_session import A32Session
from test_a32 import FakeDevice, Clock


@pytest.mark.parametrize('failure', [None, 'device', 'recorder'])
def test_close_releases_planner_even_when_session_is_retained(tmp_path, monkeypatch, failure):
    session = A32Session(tmp_path, device=FakeDevice(), clock=Clock(), start=False)
    assert session.planner is not None
    if failure:
        def fail(*args, **kwargs):
            raise OSError('close failed')
        monkeypatch.setattr(session.device if failure == 'device' else session.recorder,
                            'close' if failure == 'device' else 'stop', fail)
        with pytest.raises(OSError, match='close failed'):
            session.close()
    else:
        session.close()
    session.close()
    assert session.planner is session.input is session.output is None


def test_close_joins_control_thread_before_releasing_planner(tmp_path):
    session = A32Session(tmp_path, device=FakeDevice())
    session.close()
    assert not session._io_thread.is_alive()
    assert session.planner is session.input is session.output is None


def test_failed_side_switch_closes_unpublished_session(tmp_path, monkeypatch):
    import a32_session

    old = A32Session(tmp_path, device=FakeDevice(), start=False)
    bridge = Bridge(tmp_path, session=old)
    created = []

    def replacement(*args, **kwargs):
        session = A32Session(*args, **kwargs)
        created.append(session)
        return session

    def fail_close():
        raise OSError("device close failed")

    monkeypatch.setattr(a32_session, "A32Session", replacement)
    monkeypatch.setattr(old.device, "close", fail_close)
    try:
        with pytest.raises(OSError, match="device close failed"):
            bridge.dispatch("widget", {"id": old.generation + ":handSide", "value": 1})
        assert bridge.a32 is old and len(created) == 1
        new = created[0]
        assert not new._io_thread.is_alive()
        assert new.planner is new.input is new.output is None
    finally:
        bridge.close()
        for session in created:
            session.close()
