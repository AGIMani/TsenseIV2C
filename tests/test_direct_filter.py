import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "src"), str(ROOT / "online_control/online_motion_track/pipeline_v2")]
from online_control.online_motion_track.direct_filter import DirectJointFilter


def test_fast_motion_small_jitter_and_no_overshoot():
    f = DirectJointFilter(); f.reset({"q":0.})
    values = [f.sample({"q":.5}, .002)["q"] for _ in range(25)]
    assert values[1] > .25  # >50% of a large move within 4 ms.
    assert values[5] > .45  # >90% within 12 ms.
    assert all(0 < q <= .5 for q in values)
    assert values == sorted(values)
    f.reset({"q":0.})
    values = [f.sample({"q": .005*(-1)**i}, .002)["q"] for i in range(200)]
    assert max(abs(q) for q in values[100:]) < .001


def test_accepted_collision_pose_prevents_hidden_filter_windup():
    f = DirectJointFilter(); f.reset({"q":0.})
    for _ in range(100):
        f.sample({"q":1.},.002); f.accept({"q":0.})
    assert f.sample({"q":0.},.002) == {"q":0.}
    f.reset({"q":-.2})
    assert f.sample({"q":-.2},.002) == {"q":-.2}


@pytest.mark.parametrize("dt", [0,-1,.2,math.nan])
def test_invalid_sample_interval_rejected(dt):
    f=DirectJointFilter();f.reset({"q":0.})
    with pytest.raises(ValueError):f.sample({"q":1.},dt)


def test_invalid_values_and_joint_change_rejected():
    f=DirectJointFilter();f.reset({"q":0.})
    for target in ({"q":math.nan},{"q":math.inf},{"wrong_joint":1.}):
        with pytest.raises(ValueError):f.sample(target,.002)
