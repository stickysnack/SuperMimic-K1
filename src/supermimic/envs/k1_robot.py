"""Booster K1 robot configuration, matched to booster_mjlab's official model."""

from __future__ import annotations

from pathlib import Path

import mujoco
from mjlab.actuator import BuiltinPositionActuatorCfg
from mjlab.entity import EntityArticulationInfoCfg, EntityCfg

K1_INIT_STATE = EntityCfg.InitialStateCfg(
    pos=(0.0, 0.0, 0.5125),
    joint_pos={
        "Left_Shoulder_Roll": -1.4,
        "Left_Elbow_Yaw": -0.4,
        "Right_Shoulder_Roll": 1.4,
        "Right_Elbow_Yaw": 0.4,
        "Left_Hip_Pitch": -0.4,
        "Left_Knee_Pitch": 0.8,
        "Left_Ankle_Pitch": -0.4,
        "Right_Hip_Pitch": -0.4,
        "Right_Knee_Pitch": 0.8,
        "Right_Ankle_Pitch": -0.4,
    },
    joint_vel={".*": 0.0},
)


def _actuator(
    patterns: tuple[str, ...], *, effort: float, armature: float, stiffness: float, damping: float
) -> BuiltinPositionActuatorCfg:
    return BuiltinPositionActuatorCfg(
        target_names_expr=patterns,
        stiffness=stiffness,
        damping=damping,
        effort_limit=effort,
        armature=armature,
    )


K1_ACTUATORS = (
    # These are the stock booster_mjlab gains and reflected actuator inertias.
    _actuator((r"AAHead_yaw",), effort=6.0, armature=0.001, stiffness=4.0, damping=0.25),
    _actuator((r"Head_pitch",), effort=6.0, armature=0.001, stiffness=4.0, damping=0.25),
    _actuator(
        (r"A?(Left|Right)_Shoulder_.*", r"(Left|Right)_Elbow_.*"),
        effort=14.0,
        armature=0.001,
        stiffness=10.0,
        damping=1.0,
    ),
    _actuator(
        (r"(Left|Right)_Ankle_.*",),
        effort=38.3,
        armature=0.0565056,
        stiffness=50.0,
        damping=2.0,
    ),
    _actuator(
        (r"(Left|Right)_Hip_Pitch",), effort=68.0, armature=0.0478125, stiffness=80.0, damping=4.0
    ),
    _actuator(
        (r"(Left|Right)_Hip_Roll",), effort=76.0, armature=0.0339552, stiffness=80.0, damping=4.0
    ),
    _actuator(
        (r"(Left|Right)_Hip_Yaw",), effort=38.3, armature=0.0282528, stiffness=80.0, damping=4.0
    ),
    _actuator(
        (r"(Left|Right)_Knee_Pitch",), effort=112.0, armature=0.095625, stiffness=80.0, damping=4.0
    ),
)

K1_ACTION_SCALE = {
    r"AAHead_yaw": 0.375,
    r"Head_pitch": 0.375,
    r"A?(Left|Right)_Shoulder_.*": 0.35,
    r"(Left|Right)_Elbow_.*": 0.35,
    r"(Left|Right)_Ankle_.*": 0.1915,
    r"(Left|Right)_Hip_Pitch": 0.2125,
    r"(Left|Right)_Hip_Roll": 0.2375,
    r"(Left|Right)_Hip_Yaw": 0.1196875,
    r"(Left|Right)_Knee_Pitch": 0.35,
}

K1_JOINT_NAMES = (
    "AAHead_yaw",
    "Head_pitch",
    "ALeft_Shoulder_Pitch",
    "Left_Shoulder_Roll",
    "Left_Elbow_Pitch",
    "Left_Elbow_Yaw",
    "ARight_Shoulder_Pitch",
    "Right_Shoulder_Roll",
    "Right_Elbow_Pitch",
    "Right_Elbow_Yaw",
    "Left_Hip_Pitch",
    "Left_Hip_Roll",
    "Left_Hip_Yaw",
    "Left_Knee_Pitch",
    "Left_Ankle_Pitch",
    "Left_Ankle_Roll",
    "Right_Hip_Pitch",
    "Right_Hip_Roll",
    "Right_Hip_Yaw",
    "Right_Knee_Pitch",
    "Right_Ankle_Pitch",
    "Right_Ankle_Roll",
)

K1_TRACKED_BODIES = (
    "Trunk",
    "Head_1",
    "Head_2",
    "Left_Arm_1",
    "Left_Arm_2",
    "Left_Arm_3",
    "left_hand_link",
    "Right_Arm_1",
    "Right_Arm_2",
    "Right_Arm_3",
    "right_hand_link",
    "Left_Hip_Pitch",
    "Left_Hip_Roll",
    "Left_Hip_Yaw",
    "Left_Shank",
    "Left_Ankle_Cross",
    "left_foot_link",
    "Right_Hip_Pitch",
    "Right_Hip_Roll",
    "Right_Hip_Yaw",
    "Right_Shank",
    "Right_Ankle_Cross",
    "right_foot_link",
)

K1_ANCHOR_BODY = "Trunk"
K1_ROOT_BODY = "Trunk"
K1_FOOT_GEOM_REGEX = r"^(left|right)_foot_collision_[0-9]+$"

K1_ARTICULATION = EntityArticulationInfoCfg(actuators=K1_ACTUATORS, soft_joint_pos_limit_factor=0.9)


def get_k1_robot_cfg(xml_path: str | Path) -> EntityCfg:
    path = Path(xml_path).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(path)

    def spec_fn() -> mujoco.MjSpec:
        spec = mujoco.MjSpec.from_file(str(path))
        for side in ("left", "right"):
            body = spec.body(f"{side}_foot_link")
            if body is None:
                raise ValueError(f"missing K1 foot body: {side}_foot_link")
            collision_geoms = [g for g in body.geoms if g.contype or g.conaffinity]
            if not collision_geoms:
                raise ValueError(f"no collision geometry for {side} foot")
            for i, geom in enumerate(collision_geoms):
                geom.name = f"{side}_foot_collision_{i}"
        return spec

    return EntityCfg(
        init_state=K1_INIT_STATE,
        spec_fn=spec_fn,
        articulation=K1_ARTICULATION,
        sort_actuators=True,
    )
