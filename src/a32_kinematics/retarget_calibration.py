"""Express the web editor's A3.2 shell annotations in the SDK's CAD frames."""
from pathlib import Path

import numpy as np
import yaml

from TsenseI_retargeting.fk.types import RobotKeypointSet
from TsenseI_retargeting.fk.urdf import UrdfModel


class CalibrationMapping:
    def __init__(self, profile, side: str, sdk_urdf: Path):
        self.side = side
        self.sdk_urdf = Path(sdk_urdf)
        mapping = yaml.safe_load((profile.root / "source_mapping.yaml").read_text(encoding="utf-8"))
        names = mapping["name_mapping"][side]
        self.joint_names = names["joints"]
        self._links = {local: sdk for sdk, local in names["links"].items()}
        local_poses = UrdfModel(profile.path("urdf", side)).forward_kinematics()
        sdk_poses = UrdfModel(self.sdk_urdf).forward_kinematics()
        # The shell moved the wrist mounting origin. The finger frames have
        # identical rotations and relative positions in both CAD descriptions.
        anchor = "index_mcp_carrier_link"
        self._base_offset = sdk_poses[anchor][:3, 3] - local_poses[names["links"][anchor]][:3, 3]
        offset = np.eye(4)
        offset[:3, 3] = self._base_offset
        for sdk, local in names["links"].items():
            if sdk != "hand_base_link" and not np.allclose(
                offset @ local_poses[local], sdk_poses[sdk], atol=1e-10, rtol=0
            ):
                raise ValueError(f"{side} hand CAD frame differs from retarget SDK: {local}")
        # The local URDF also exposes an identity palm link for annotations.
        self._links[f"{side.title()}_hand_palm_link"] = "hand_base_link"

    def convert(self, keypoints: RobotKeypointSet) -> dict:
        if keypoints.hand_side != self.side or keypoints.base_link != "base_link" or keypoints.unit != "meter":
            raise ValueError("标定手别、基座或长度单位与当前机械手不匹配")
        data = keypoints.to_dict()
        data.update(model_id="TsenseI_v3_2_withid_20261116", base_link="hand_base_link",
                    urdf_path=self.sdk_urdf.name)
        for row in data["keypoints"]:
            link = self._links.get(row["link"])
            if link is None:
                raise ValueError(f"标定点 {row['id']} 的连杆未映射到 SDK: {row['link']}")
            row["link"] = link
            if link == "hand_base_link":
                row["local_xyz"] = (self._base_offset + row["local_xyz"]).tolist()
        return data
