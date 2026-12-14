"""A3.2 v1.2 finger pads/tips participate in proximity and stop checks."""
from pathlib import Path
import sys
from xml.sax.saxutils import quoteattr

import numpy as np
import pytest
import trimesh

mujoco = pytest.importorskip("mujoco")
ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "src"), str(ROOT / "tools")]
from hand_profiles import load_hand_profile
from TsenseI_retargeting.fk.urdf import UrdfModel

PROFILE = load_hand_profile("A3.2_v1.2")
DISTAL = []
for node in UrdfModel(PROFILE.path("urdf")).root.findall("link"):
    name = node.get("name")
    if name.endswith("_DIP_link") or name.endswith("_thumb_PIP_link"):
        collision = node.find("collision")
        filename = collision.find("geometry/mesh").get("filename")
        DISTAL.append(dict(link=name, name=collision.get("name"), finger=name.split("_")[2],
                           mesh_files={side:filename.replace("/left/", f"/{side}/") for side in ("left", "right")}))
assert len(DISTAL) == 5


@pytest.mark.parametrize("spec", DISTAL, ids=lambda s: s["finger"])
def test_distal_hull_is_the_supplied_convex_mesh(spec):
    for side in ("left", "right"):
        path = PROFILE.path("mjcf", side).parent / spec["mesh_files"][side]
        mesh = trimesh.load_mesh(path)
        assert mesh.is_watertight
        # Coplanar triangles have float32 roundoff after STL export.
        assert mesh.volume == pytest.approx(mesh.convex_hull.volume, rel=1e-6)
        assert mesh.volume > 0
        assert max(mesh.extents) > .01


@pytest.mark.parametrize("spec", DISTAL, ids=lambda s: s["finger"])
@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("surface,axis,reflection,quat", [
    ("finger_pad", 0, [-1, -1, 1], [0, 0, 0, 1]),
    ("fingertip", 2, [1, -1, -1], [0, 1, 0, 0]),
])
def test_distal_surfaces_detect_clearance_then_contact(spec, side, surface, axis, reflection, quat):
    path = PROFILE.path("mjcf", side).parent / spec["mesh_files"][side]
    vertices = trimesh.load_mesh(path, process=False).vertices
    anchor = vertices[np.argmax(vertices[:, axis])]
    for gap in (.001, -.0005):
        translation = anchor - anchor * reflection
        translation[axis] += gap
        xml = f'''<mujoco><asset><mesh name="tip" file={quoteattr(str(path))}/></asset>
          <worldbody><body name="fixed"><geom name="fixed" type="mesh" mesh="tip" contype="1" conaffinity="2"/></body>
            <body name="moving" pos="{' '.join(map(str, translation))}" quat="{' '.join(map(str, quat))}">
              <freejoint/><geom name="moving" type="mesh" mesh="tip" mass=".01" contype="2" conaffinity="1"/>
            </body></worldbody></mujoco>'''
        model = mujoco.MjModel.from_xml_string(xml)
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        distance = mujoco.mj_geomDistance(model, data, 0, 1, .1, np.zeros(6))
        if gap > 0:
            assert data.ncon == 0
            assert distance == pytest.approx(gap, abs=2e-8)
        else:
            assert data.ncon > 0, f"{spec['finger']} {surface} contact was missed"
            assert distance < -.0001


@pytest.mark.parametrize("side", ["left", "right"])
def test_full_hand_tip_contacts_reach_stop_guard(side):
    from online_control.online_motion_track.pipeline_v3_0.collision import StopCollisionGuard
    guard = StopCollisionGuard(PROFILE, side)
    assert guard.filter.data.ncon == 0
    limits = PROFILE.joint_limits(side)
    rng = np.random.default_rng(0)  # Crossing distal shells inside the new joint ranges.
    crossed = {name: rng.uniform(lo, hi) for name, (lo, hi) in limits.items()}
    guard.filter.sync_pose_from_dict(crossed)
    pairs = guard.filter.collision_pair_distances()
    tip_names = {spec["name"] for spec in DISTAL}
    assert any(row["g1"] in tip_names and row["g2"] in tip_names
               and row["distance_mm"] < -.5 for row in pairs)
    guard.filter.sync_pose_from_dict(PROFILE.init_pose(side))
    projected = guard.project(crossed)
    assert guard.diagnostics["limited"]
    assert any(abs(projected[name] - crossed[name]) > 1e-4 for name in crossed)
    guard.filter.sync_pose_from_dict(projected)
    assert all(row["distance_mm"] >= -1e-4 for row in guard.filter.collision_pair_distances())
