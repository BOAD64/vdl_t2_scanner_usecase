# suppress because param unpacking **DELAY_PARAMS in BoosterActuatorCfg
# pyright: reportArgumentType=false

import mujoco

from pathlib import Path
from mjlab.entity import EntityCfg, EntityArticulationInfoCfg

from .actuators import BoosterMotorSpec, BoosterActuatorCfg
from .constants import T2_BASE_ACTUATORS

T2_HANDS_XML = Path(__file__).parent / "xmls" / "t2_revo2_hands.xml"
T2_XML = Path(__file__).parent / "xmls" / "t2.xml"

# from booster train + booster mjlab
DELAY_MAX = 8
DELAY_MIN = 2
# from booster mjlab
DELAY_HOLD_PROB = 0.3

DELAY_PARAMS = {"delay_max_lag": DELAY_MAX, "delay_min_lag": DELAY_MIN, "delay_hold_prob": DELAY_HOLD_PROB}


def _generate_actuators(spec_targets: dict[BoosterMotorSpec, tuple[str, ...]],) -> tuple[BoosterActuatorCfg, ...]:
    return tuple(
        BoosterActuatorCfg(
            motor_spec=spec, 
            target_names_expr=targets, 
            **DELAY_PARAMS
        ) for spec, targets in spec_targets.items()
    )

# TODO: implement hand actuators. Hands only have 6 actuators per hand. fingers can only close and open. 
#       research multi joint on one actuator. JointEquality and Yam gripper is a good place to start.
def get_t2_cfg(with_hands: bool = False) -> EntityCfg:
    path = str(T2_HANDS_XML) if with_hands else str(T2_XML)

    # nested to have access to path. 
    def get_spec() -> mujoco.MjSpec:
        mj_spec = mujoco.MjSpec.from_file(path)
        # delete xml actuators, custom are used instead
        for xml_actuator in list(mj_spec.actuators):
            mj_spec.delete(xml_actuator)
        # delete floor, custom are used instead
        floor = mj_spec.geom("floor")
        if floor is not None:
            mj_spec.delete(floor)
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


# Copied from Booster Train with minimal edits
def get_action_scale(cfg : EntityCfg):
    assert cfg.articulation, "no articulation"
    assert cfg.articulation.actuators, "no actuators"

    action_scale: dict = {}

    for actuator_cfg in cfg.articulation.actuators:
        if not isinstance(actuator_cfg, BoosterActuatorCfg):
            continue

        effort = actuator_cfg.effort_limit
        stiffness = actuator_cfg.stiffness
        joint_names = actuator_cfg.target_names_expr
        if not isinstance(effort, dict):
            effort = {name: effort for name in joint_names}
        if not isinstance(stiffness, dict):
            stiffness = {name: stiffness for name in joint_names}
        for joint_name in joint_names:
            if joint_name in effort and joint_name in stiffness and stiffness[joint_name]:
                action_scale[joint_name] = 0.25 * effort[joint_name] / stiffness[joint_name]

    return action_scale
        

# Copied from booster_mjlab, debug bot by running this py file
if __name__ == "__main__":
    import mujoco.viewer as viewer
    from mjlab.entity.entity import Entity

    robot = Entity(get_t2_cfg(with_hands=False))

    viewer.launch(robot.spec.compile())