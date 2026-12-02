# suppress because param unpacking **DELAY_PARAMS in BoosterActuatorCfg
# pyright: reportArgumentType=false

import mujoco

from pathlib import Path
from mjlab.entity import EntityCfg, EntityArticulationInfoCfg

from .actuators import BoosterMotorSpec, BoosterActuatorCfg, get_para_motor_spec
from .actuators import (
    B4522_35,
    B6030_24,
    B6025_24,
    B7629_22,
    WAIST_PARA,
    ANKLE_PARA
)

T2_HANDS_XML = Path(__file__).parent / "xmls" / "t2_revo2_hands.xml"
T2_XML = Path(__file__).parent / "xmls" / "t2.xml"

# from booster train + booster mjlab
DELAY_MAX = 8
DELAY_MIN = 2
# from booster mjlab
DELAY_HOLD_PROB = 0.3

DELAY_PARAMS = {"delay_max_lag": DELAY_MAX, "delay_min_lag": DELAY_MIN, "delay_hold_prob": DELAY_HOLD_PROB}

T2_BASE_ACTUATORS: dict[BoosterMotorSpec, tuple[str, ...]] = {
    B4522_35: (
        "aa_head_yaw_joint", 
        "head_pitch_joint", 
        ".*_wrist_pitch_joint", 
        ".*_wrist_yaw_joint", 
        ".*_wrist_roll_joint",
    ),
    B6030_24: (
        ".*_shoulder_pitch_joint",
    ),
    B6025_24: (
        ".*_shoulder_roll_joint",
        ".*_elbow_pitch_joint",
        ".*_elbow_yaw_joint",
    ),
    B7629_22: (
        "waist_yaw_joint",
        ".*_hip_pitch_joint",
        ".*_hip_roll_joint",
        ".*_hip_yaw_joint",
        ".*_knee_pitch_joint",
    ),
    get_para_motor_spec(B6025_24, WAIST_PARA, 0): ("waist_pitch_joint",),
    get_para_motor_spec(B6025_24, WAIST_PARA, 1): ("waist_roll_joint",),
    get_para_motor_spec(B6025_24, ANKLE_PARA, 0): (".*_ankle_pitch_joint",),
    get_para_motor_spec(B6025_24, ANKLE_PARA, 1): (".*_ankle_roll_joint",),
}


def _generate_actuators(spec_targets: dict[BoosterMotorSpec, tuple[str, ...]],) -> tuple[BoosterActuatorCfg, ...]:
    return tuple(
        BoosterActuatorCfg(
            motor_spec=spec, 
            target_names_expr=targets, 
            **DELAY_PARAMS
        ) for spec, targets in spec_targets.items()
    )


def get_t2_cfg(with_hands: bool = False):
    path = str(T2_HANDS_XML) if with_hands else str(T2_XML)

    # nested to have access to path. 
    def get_spec() -> mujoco.MjSpec:
        mj_spec = mujoco.MjSpec.from_file(path)
        for xml_actuator in list(mj_spec.actuators):
            mj_spec.delete(xml_actuator)
        return mj_spec


    return EntityCfg(
        spec_fn=get_spec,
        init_state=EntityCfg.InitialStateCfg(
            pos=(0.0, 0.0, 1.05),
            joint_pos={
                ".*_shoulder_pitch_joint": 0.2,
                "left_shoulder_roll_joint": -1.3,
                "right_shoulder_roll_joint": 1.3,
                "left_elbow_yaw_joint": -0.5,
                "right_elbow_yaw_joint": 0.5,
            },
            joint_vel={".*": 0.0},
        ),
        articulation=EntityArticulationInfoCfg(
            soft_joint_pos_limit_factor=0.9,
            actuators=_generate_actuators(T2_BASE_ACTUATORS)
        ),
    )

# Copied from booster_mjlab, debug bot by running this py file
if __name__ == "__main__":
    import mujoco.viewer as viewer
    from mjlab.entity.entity import Entity

    robot = Entity(get_t2_cfg(with_hands=True))

    viewer.launch(robot.spec.compile())