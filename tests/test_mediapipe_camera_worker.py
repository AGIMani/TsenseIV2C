"""Camera data flow without access to a physical camera or arm."""
from types import SimpleNamespace
import threading
import time

import pytest

from online_control.online_motion_track.main import Application
from online_control.online_motion_track.mediapipe_camera import CameraRelay, observation
from online_control.online_motion_track.source_worker import CameraWorker


def relay_fixture():
    relay = object.__new__(CameraRelay)
    relay.lock = threading.Lock()
    relay.changed = None
    relay.filtering = True
    relay.running = True
    relay.epoch = 0
    relay.packet = dict(revision=0, hand=None, source_metadata={})
    relay.close = lambda: None
    return relay


def publish(relay, revision, hand=True, age=0.):
    stamp = time.monotonic()-age
    relay._publish(dict(revision=revision, hand={'label':'Right'} if hand else None,
        source_metadata=dict(captured=stamp, received=stamp, capture_unix_ms=time.time()*1000-age*1000,
                             camera_size=[640,480], inference_ms=8., event='tracking' if hand else 'no_hand'),
        raw_detection={}))
    return stamp


def test_selection_never_substitutes_other_side():
    points = [SimpleNamespace(x=0.,y=.5,z=-1.)]*21
    result = SimpleNamespace(handedness=[[SimpleNamespace(category_name='Left',score=.9)]],
                             hand_world_landmarks=[points], hand_landmarks=[points])
    hand, raw, index = observation(result, 'Right')
    assert hand is None and index == -1 and len(raw['normalized'][0]) == 21
    hand, _, index = observation(result, 'Left')
    assert index == 0 and hand['world'][0] == [0., .5, -1.]


def test_lost_hand_cancels_inflight_target_even_after_reacquisition():
    relay = relay_fixture()
    publish(relay, 1)
    old = relay.latest('session')
    publish(relay, 2, False)
    publish(relay, 3)
    assert not relay.commit_if_current('session', old, lambda: pytest.fail('obsolete target'))
    publish(relay, 4, age=.5)
    assert relay.latest('session')['hand'] is None


def test_only_newest_frame_is_solved_without_browser_polling():
    relay = relay_fixture()
    started, release, done = threading.Event(), threading.Event(), threading.Event()
    packets, committed = [], []
    def solve(packet, commit):
        packets.append(packet)
        if len(packets) == 1:
            started.set()
            release.wait(1.)
        commit(lambda: committed.append(packet))
        if len(packets) == 2:
            done.set()
        return dict(tracking=True)
    session = SimpleNamespace(control=SimpleNamespace(touch=lambda:None), process_background=solve)
    worker = CameraWorker('session', session, relay, 'mediapipe')
    try:
        worker.touch_client()
        publish(relay, 1)
        assert started.wait(1.)
        publish(relay, 2)
        relay.filtering = False
        stamp = publish(relay, 3)
        release.set()
        assert done.wait(1.)
        assert len(packets) == len(committed) == 2
        assert packets[-1]['timestamp_ms'] == stamp*1000
        assert not packets[-1]['mediapipe_filter_enabled']
        assert packets[-1]['source_age_ms'] >= 0
        assert packets[-1]['camera_size'] == [640,480]
    finally:
        release.set()
        worker.close()


def test_native_mode_blocks_external_frames_and_public_camera_access():
    app = Application(public=True)
    with pytest.raises(ValueError, match='本机'):
        app.create(dict(input_source='mediapipe',camera_source='native_mediapipe'))
    app.sessions['native'] = SimpleNamespace(camera_source='native_mediapipe')
    with pytest.raises(ValueError, match='不接收'):
        app.frame(dict(session='native',hand=None))
    app.sessions.clear()
    app.close()
