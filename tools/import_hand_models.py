"""Import the pinned hand-models shell into an empty output directory."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "src")]
from TsenseI_retargeting.fk import RobotKeypointFK, UrdfModel
from generate_profile_collision import build_mjcf

VERSION = "A3.2_v1.2"
REVISION = "1eb417063854bf183be48152e5374804fefa84ce"
FINGERS = {"thumb": "thumb", "index": "index", "middle": "mid", "ring": "ring", "little": "pinky"}


# The pinned stator OBJs contain several disconnected parts. The first closed
# component is the cylindrical housing on the back of each finger.
BARRELS = {
    "index_proximal_phalanx_stator_case_skin": 650,
    "thumb_metacarpal_stator_case_skin": 650,
    "thumb_proximal_phalanx_stator_case_skin": 452,
}


def keep_exterior(robot):
    for link in robot.findall("link"):
        for visual in link.findall("visual"):
            stem = Path(visual.find("geometry/mesh").get("filename")).stem
            if stem in BARRELS:
                visual.set("name", visual.get("name").replace("_stator_case_skin", "_barrel"))
            elif not stem.endswith(("_cover_surface", "_pad_surface")):
                link.remove(visual)
    if len(robot.findall(".//visual")) != 47:
        raise ValueError("Expected 37 exterior surfaces and 10 finger barrels")


def aliases(side, robot):
    # Use SDK channel semantics, never the ordinal position in the source XML.
    suffixes = {
        "thumb_base_rotation_axis1_joint": "thumb_rota_block_joint",
        "thumb_base_rotation_axis2_joint": "thumb_rotaback_joint2",
        "thumb_mcp_flexion_extension_joint": "thumb_MCP_joint",
        "thumb_ip_flexion_extension_joint": "thumb_PIP_joint",
    }
    for finger, channel in FINGERS.items():
        if finger == "thumb":
            continue
        for source, target in (("mcp_flexion_extension", "MCP"), ("mcp_abduction_adduction", "swing"),
                               ("pip_flexion_extension", "PIP"), ("dip_flexion_extension", "DIP")):
            suffixes[f"{finger}_{source}_joint"] = f"{channel}_{target}_joint"
    joints = {name: f"{side}_hand_{suffix}" for name, suffix in suffixes.items()}
    links = {"palm_link": "palm_link"}
    if set(joints) != {j.get("name") for j in robot.findall("joint")}:
        raise ValueError("Expected the v1.2 joint set")
    for joint in robot.findall("joint"):
        links[joint.find("child").get("link")] = joints[joint.get("name")].replace("_joint", "_link")
    return joints, links


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def save_yaml(path, value):
    path.write_text(yaml.safe_dump(value, sort_keys=False, allow_unicode=True), encoding="utf-8")


def adapt_calibration(data, side, links, urdf):
    expected = dict(schema_version=1, source_skeleton="mediapipe_hands_21", unit="meter",
                    model_format="urdf", frame_type="link", hand_side=side, base_frame="palm_link")
    if any(data.get(key) != value for key, value in expected.items()):
        raise ValueError(f"Invalid calibration metadata for {side}")
    rows = sorted(data["keypoints"], key=lambda row: row["id"])
    if [row["id"] for row in rows] != list(range(21)):
        raise ValueError("Expected exactly one landmark per ID")
    points = []
    for i, row in enumerate(rows):
        point = dict(row)
        point["link"] = links[point.pop("frame")]
        if np.shape(point["local_xyz"]) != (3,) or not np.isfinite(point["local_xyz"]).all():
            raise ValueError(f"Invalid coordinates at {i}")
        point["parent"] = None if not i else rows[0 if i % 4 == 1 else i-1]["source_name"]
        point["child"] = rows[i+1]["source_name"] if i % 4 else None
        point["annotation_status"] = "auto_initialized"
        points.append(point)
    return dict(schema_version=1, source_skeleton=data["source_skeleton"], robot_name=VERSION,
                urdf_path="urdf/" + urdf.name, urdf_sha256=digest(urdf), unit=data["unit"],
                base_link=links[data["base_frame"]], hand_side=side, quality_status="Draft",
                annotation_version=1, keypoints=points)


def verify_landmarks(source_urdf, data, joints, urdf, calibration):
    """Compare the SDK-format FK against points transformed in source link frames."""
    original = UrdfModel(source_urdf)
    converted = RobotKeypointFK(urdf, calibration)
    rows = sorted(data["keypoints"], key=lambda row: row["id"])
    installed = yaml.safe_load(calibration.read_bytes())["keypoints"]
    for raw, saved in zip(rows, installed, strict=True):
        if any(raw[key] != saved[key] for key in ("id", "source_name", "local_xyz", "weight")):
            raise ValueError(f"Landmark changed during import: {raw['source_name']}")
    limits = original.joint_limits()
    rng = np.random.default_rng(321)
    for sample in range(101):
        pose = {name: rng.uniform(lo, hi) if sample else 0. for name, (lo, hi) in limits.items()}
        transforms = original.forward_kinematics(pose)
        expected = [(transforms[row["frame"]] @ [*row["local_xyz"], 1.])[:3] for row in rows]
        actual = converted.compute({joints[name]: angle for name, angle in pose.items()})
        np.testing.assert_allclose(actual, expected, rtol=0., atol=1e-12, err_msg=str(urdf))


def import_side(source, output, side, order):
    annotation = source / "urdf/retarget" / f"{side}.yaml"
    data = yaml.safe_load(annotation.read_bytes())
    path = source / "urdf" / side / "urdf/hand.urdf"
    if (annotation.parent / data["model_path"]).resolve() != path.resolve() or digest(path) != data["model_sha256"]:
        raise ValueError("URDF path or fingerprint does not match calibration")
    robot = ET.parse(path).getroot()
    if [j.get("name") for j in robot.findall("joint")] != [j["joint"] for j in order]:
        raise ValueError("URDF and control-order.json disagree")
    joints, links = aliases(side, robot)
    source_joints = {j.get("name"): {child.tag: dict(child.attrib) for child in j}
                     for j in robot.findall("joint")}
    robot.set("a32_joint_coordinates", "a32-signed-swing-v2")
    robot.set("a32_thumb_zero_alignment", "source-A3.2_v1.2")
    materials = {m.get("name"): m.find("color").get("rgba") for m in robot.findall("material")}
    for joint in robot.findall("joint"):
        joint.set("name", joints[joint.get("name")])
        for tag in ("parent", "child"):
            ref = joint.find(tag)
            ref.set("link", links[ref.get("link")])
    for link in robot.findall("link"):
        link.set("name", links[link.get("name")])
    keep_exterior(robot)
    for material in robot.findall(".//visual/material"):
        if material.find("color") is None:
            ET.SubElement(material, "color", rgba=materials[material.get("name")])
    # Both existing WebGL viewers load binary STL. Keep the visual origin,
    # original mesh axes, dimensions and per-instance material.
    for mesh in robot.findall(".//mesh"):
        original = (path.parent / mesh.get("filename")).resolve()
        rel = original.relative_to((path.parent.parent / "meshes").resolve()).with_suffix(".stl")
        barrel_faces = BARRELS.get(original.stem)
        if barrel_faces:
            rel = rel.with_name(rel.name.replace("_stator_case_skin", "_barrel"))
        dest = output / "meshes" / side / rel
        if not dest.exists():
            dest.parent.mkdir(parents=True, exist_ok=True)
            if original.suffix.lower() == ".stl":
                shutil.copyfile(original, dest)
            else:
                surface = trimesh.load_mesh(original, process=False)
                if barrel_faces:
                    surface.update_faces(np.arange(barrel_faces))
                    check = surface.copy()
                    check.remove_unreferenced_vertices()
                    check.merge_vertices()
                    if not check.is_watertight or check.body_count != 1:
                        raise ValueError(f"Invalid finger barrel: {original}")
                surface.export(dest)
        mesh.set("filename", "../" + dest.relative_to(output).as_posix())
    urdf = output / "urdf" / f"{side}.urdf"
    ET.indent(robot)
    ET.ElementTree(robot).write(urdf, encoding="utf-8", xml_declaration=True)
    suffix = "_right" if side == "right" else ""
    files = dict(urdf=f"urdf/{side}.urdf", keypoints=f"robot_keypoints_21{suffix}.yaml",
                 mjcf=f"mjcf/{side}.xml", eval_config=f"eval_config{suffix}.yaml")
    save_yaml(output / files["keypoints"], adapt_calibration(data, side, links, urdf))
    verify_landmarks(path, data, joints, urdf, output / files["keypoints"])
    active = [joint.get("name") for joint in robot.findall("joint")]
    save_yaml(output / f"q_init{suffix}.yaml", {"q": dict.fromkeys(active, 0.)})
    groups = {f: {"joints": [name for name in active if f"_hand_{f}_" in name]} for f in FINGERS.values()}
    group_file = f"joint_groups{suffix}.yaml"
    save_yaml(output / group_file, dict(active_joints=active, fingers=groups))
    save_yaml(output / files["eval_config"], dict(robot_name=VERSION, urdf_path=files["urdf"],
              keypoint_config=files["keypoints"], joint_groups=group_file, base_link="palm_link", active_joints=active))
    write_collision(urdf, output / files["mjcf"], side)
    return files, dict(joints=joints, links=links, source_joints=source_joints, source_urdf_sha256=digest(path),
                       source_yaml_sha256=digest(annotation))


def write_collision(urdf, output_path, side):
    robot = ET.parse(urdf).getroot()
    # The full dynamics MJCF has additional passive DOFs. The web guards
    # require one position per URDF joint and the same 24 convex hulls.
    geometry = {"mirror_axis": "y", "geoms": []}
    for link in robot.findall("link"):
        name = link.get("name")
        finger = next((i for i, f in enumerate(FINGERS.values()) if f"_hand_{f}_" in name), None)
        bit = 0 if finger is None else 1 << finger
        for shape in link.findall("collision"):
            if any(float(x) for field in ("xyz", "rpy") for x in shape.find("origin").get(field).split()):
                raise ValueError("Expected link-local convex hull")
            mesh = shape.find("geometry/mesh")
            if mesh.get("scale") is not None:
                raise ValueError("Expected metre-scale convex hull")
            geometry["geoms"].append(dict(name=shape.get("name"), link=name, type="mesh",
                mesh_files={side: mesh.get("filename")}, contype=bit, conaffinity=31 ^ bit if bit else 0))
    if len(geometry["geoms"]) != 24:
        raise ValueError("Expected 24 convex hulls")
    mjcf = build_mjcf(UrdfModel(urdf), geometry, side, VERSION)
    ET.indent(mjcf)
    ET.ElementTree(mjcf).write(output_path, encoding="utf-8", xml_declaration=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkout", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if subprocess.check_output(["git", "-C", args.checkout, "rev-parse", "HEAD"], text=True).strip() != REVISION:
        parser.error(f"Expected hand-models at {REVISION}")
    models = args.checkout / "models/A3.2"
    source = models / "shell" / VERSION
    checksums = {name.removeprefix("./"): value for value, name in
                 (line.split(maxsplit=1) for line in (models / "SHA256SUMS").read_text().splitlines())}
    for path in [source / "control-order.json", *(source / "urdf").rglob("*")]:
        if path.is_file() and checksums[path.relative_to(models).as_posix()] != digest(path):
            raise ValueError(f"Source checksum mismatch: {path}")
    order = json.loads((source / "control-order.json").read_bytes())["hands"]
    if args.output.exists() and any(args.output.iterdir()):
        parser.error("Use an empty output directory to avoid overwriting local calibration")
    for sub in ("urdf", "mjcf"):
        (args.output / sub).mkdir(parents=True, exist_ok=True)
    profile = dict(schema_version=1, model_id=VERSION, display_name="A3.2 v1.2",
                   coordinate_space="urdf_radians", sides={}, fixed_joints={}, mirror_axis="y",
                   collision_scope="different_fingers_only", retarget_backend="tsensei-retarget",
                   retarget={"pinch_enabled": True})
    mapping = dict(source="https://github.com/AGIMani/hand-models.git", revision=REVISION,
                   path=source.relative_to(args.checkout).as_posix(), name_mapping={})
    for side in ("left", "right"):
        profile["sides"][side], mapping["name_mapping"][side] = import_side(
            source, args.output, side, order[side]["urdf_joint_order"])
    save_yaml(args.output / "hand_profile.yaml", profile)
    mapping["installed_sha256"] = {
        path.relative_to(args.output).as_posix(): digest(path)
        for path in sorted(args.output.rglob("*")) if path.suffix in (".urdf", ".stl", ".xml")}
    save_yaml(args.output / "source_mapping.yaml", mapping)


if __name__ == "__main__":
    main()
