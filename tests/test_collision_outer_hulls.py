"""Validate imported collision hulls and the standalone envelope tools."""
from pathlib import Path
import hashlib
import io
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pytest
import trimesh
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "src"), str(ROOT / "tools")]
from hand_profiles import load_hand_profile
from collision_outer_hull import DEFAULT_ERROR, outer_envelope, update_urdf_collisions


@pytest.mark.parametrize("side", ["left", "right"])
def test_imported_convex_meshes_match_pinned_manifest(side):
    profile = load_hand_profile()
    path = profile.path("urdf", side)
    hrefs = ET.parse(path).findall("link/collision/geometry/mesh")
    assert len(hrefs) == 24
    assert len({node.get("filename") for node in hrefs}) == 24
    manifest = yaml.safe_load((profile.root / "source_mapping.yaml").read_bytes())
    for node in hrefs:
        mesh_path = (path.parent / node.get("filename")).resolve()
        relative = mesh_path.relative_to(profile.root).as_posix()
        assert hashlib.sha256(mesh_path.read_bytes()).hexdigest() == manifest["installed_sha256"][relative]
        mesh = trimesh.load_mesh(mesh_path)
        # Coplanar facets in the upstream STL can fail exact facet tests.
        assert mesh.volume > 0
        assert mesh.volume == pytest.approx(mesh.convex_hull.volume, rel=1e-6, abs=0.)


@pytest.mark.parametrize("side", ["left", "right"])
def test_runtime_meshes_share_urdf_envelopes_preserve_pairs_and_initial_pose(side):
    profile = load_hand_profile()
    urdf = profile.path("urdf", side)
    mjcf = profile.path("mjcf", side)
    expected = {g.get("name"): (urdf.parent / g.find("geometry/mesh").get("filename")).resolve()
                for g in ET.parse(urdf).findall("link/collision")}
    xml = ET.parse(mjcf)
    assets = {node.get("name"): (mjcf.parent / node.get("file")).resolve()
              for node in xml.findall("asset/mesh")}
    assert {g.get("name"): assets[g.get("mesh")] for g in xml.findall("worldbody//geom")} == expected
    model = mujoco.MjModel.from_xml_path(str(mjcf))
    assert model.nq == model.njnt == 20
    assert model.ngeom == 24
    assert np.all(model.geom_type == mujoco.mjtGeom.mjGEOM_MESH)
    data = mujoco.MjData(model)
    for name, value in profile.init_pose(side).items():
        data.qpos[model.joint(name).qposadr] = value
    mujoco.mj_forward(model, data)
    assert data.ncon == 0
    fingers = [model.body(body).name.split("_")[2] if model.body(body).name != "palm_link" else None
               for body in model.geom_bodyid]
    pairs = {(a, b) for a in range(model.ngeom) for b in range(a + 1, model.ngeom)
             if (model.geom_contype[a] & model.geom_conaffinity[b]) or
                (model.geom_contype[b] & model.geom_conaffinity[a])}
    assert len(pairs) == 160
    assert pairs == {(a, b) for a, f in enumerate(fingers) for b, g in enumerate(fingers)
                     if a < b and f and g and f != g}


def test_outer_hull_reduces_curved_shell_and_is_deterministic():
    sphere = trimesh.creation.icosphere(subdivisions=3)
    points = sphere.vertices * np.array([.012, .009, .020]) + [.004, -.002, .008]
    raw, metrics = outer_envelope(points)
    repeated, _ = outer_envelope(points[::-1])
    assert repeated == raw
    assert metrics["vertices"] < len(points) / 2
    assert metrics["max_excess_mm"] <= DEFAULT_ERROR * 1000
    mirror = np.array([1, -1, 1])
    mirrored, _ = outer_envelope(points * mirror, fit_mirror=mirror)
    a = np.unique(trimesh.load_mesh(io.BytesIO(raw), file_type="stl", process=False).vertices, axis=0)
    b = np.unique(trimesh.load_mesh(io.BytesIO(mirrored), file_type="stl", process=False).vertices * mirror, axis=0)
    np.testing.assert_array_equal(a, b)


def test_collision_rewrite_preserves_noncollision_xml_and_skips_empty_links(tmp_path):
    path = tmp_path / "sample.urdf"
    before = '''<robot name="fixture"><link name="empty" />
  <link name="part"><visual><origin xyz="1 2 3"/><geometry><mesh filename="cad.stl" scale=".001 .001 .001"/></geometry></visual>
    <collision><origin xyz="1 2 3"/><geometry><mesh filename="cad.stl"/></geometry></collision>
    <inertial><mass value="0.023" /></inertial></link>
  <joint name="unchanged" type="fixed"><origin xyz="4 5 6"/></joint></robot>'''
    path.write_text(before)
    update_urdf_collisions(path, {"part": "../mjcf/collision_meshes/part.stl"})
    after = path.read_text()
    import re
    without = lambda text: re.sub(r"<collision\b[^>]*>.*?</collision>", "", text, flags=re.S)
    assert without(before) == without(after)
    update_urdf_collisions(path, {"part": "../mjcf/collision_meshes/part.stl"})
    assert path.read_text() == after


def test_duplicate_collision_elements_merge_without_trailing_whitespace(tmp_path):
    path = tmp_path / "duplicate.urdf"
    path.write_text('''<robot name="fixture"><link name="part">
    <collision><geometry><mesh filename="a.stl"/></geometry></collision>
    <collision><geometry><mesh filename="b.stl"/></geometry></collision>
  </link></robot>''')
    update_urdf_collisions(path, {"part": "../mjcf/collision_meshes/part.stl"})
    assert len(ET.parse(path).findall("link/collision")) == 1
    assert all(line == line.rstrip() for line in path.read_text().splitlines())
