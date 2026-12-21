# SPDX-License-Identifier: Apache-2.0
"""Root-relative zero poses, indexed by the URDF's link and joint names."""

import numpy as np
from urchin import URDF


class Frames:
    def __init__(self, path):
        self.robot = URDF.load(path, lazy_load_meshes=True)
        self.joints = self.robot.joint_map
        self.parents = {joint.child: joint for joint in self.joints.values()}
        if len(self.parents) != len(self.joints):
            raise ValueError("a link cannot have multiple parent joints")
        self.poses = self.robot.link_fk(use_names=True)
        for name, pose in self.poses.items():
            if not np.isfinite(pose).all():
                raise ValueError(f"invalid transform for {name}")

    def position(self, joint):
        return self.poses[joint.child][:3, 3]

    def axis(self, joint):
        return self.poses[joint.child][:3, :3] @ joint.axis

    def moving_chain(self, joint):
        chain = []
        while joint is not None:
            if joint.joint_type != "fixed":
                chain.append(joint.name)
            joint = self.parents.get(joint.parent)
        return tuple(reversed(chain))
