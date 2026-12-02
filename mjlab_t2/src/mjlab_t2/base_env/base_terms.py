import math
from mjlab.entity import EntityCfg
from mjlab.envs import mdp
from mjlab.envs.mdp.actions import JointPositionActionCfg
from mjlab.managers.termination_manager import TerminationTermCfg
from mjlab.managers.observation_manager import ObservationGroupCfg, ObservationTermCfg
from mjlab.utils.noise import UniformNoiseCfg as Unoise
from mjlab_t2.entities.t2 import DEFAULT_NAME, get_action_scale

# TODO: base domain randomization
# _BASE_EVENTS already covered, single reset term.

BASE_OBSERVATIONS = {
    "gravity": ObservationTermCfg(
        func=mdp.projected_gravity,
        noise=Unoise(n_min=-0.05, n_max=0.05),
    ),
    "gyro": ObservationTermCfg(
        func=mdp.builtin_sensor,
        params={"sensor_name": f"{DEFAULT_NAME}/angular-velocity"},
        noise=Unoise(n_min=-0.2, n_max=0.2), 
    ),
    "joint_pos": ObservationTermCfg(
        func=mdp.joint_pos_rel,
        noise=Unoise(n_min=-0.01, n_max=0.01),
    ),
    "joint_vel": ObservationTermCfg(
        func=mdp.joint_vel_rel,
        noise=Unoise(n_min=-0.5, n_max=0.5),
    ),
    "last_action": ObservationTermCfg(
        func=mdp.last_action,
        params={"action_name": "joint_pos"},
    ),
}

# add on-top of actor observations.
GENERIC_CRITIC_OBSERVATIONS = {
    "velocimeter": ObservationTermCfg(
        func=mdp.builtin_sensor,
        params={"sensor_name": f"{DEFAULT_NAME}/linear-velocity"},
    )
}

BASE_TERMINATIONS = {
    "time_out": TerminationTermCfg(
        func=mdp.time_out, 
        time_out=True,
    ),
    # resets envs with NaN/Inf in their physics state, instead of crashing your 7 hours into 12 hour run
    "nan_detected": TerminationTermCfg(
        func=mdp.nan_detection, 
        time_out=False,
    ),
    # 60 deg because thats what booster_deploy uses (grav_dir > 0.5 rad = damping)
    "fallen": TerminationTermCfg(
        func=mdp.bad_orientation,
        params={"limit_angle": math.radians(60.0)},
        time_out=False,
    ),
}


def get_full_body_actions(robot_cfg: EntityCfg) -> dict:
    return {
        # Can not change joint order by applying preserve_order! 
        # That functionality has bad docs and does not keep joint order. only site and tendon: https://github.com/mujocolab/mjlab/issues/922
        "joint_pos": JointPositionActionCfg(
            entity_name=DEFAULT_NAME,
            actuator_names=(".*",),   
            scale=get_action_scale(robot_cfg),
            use_default_offset=True,  # action 0 = default pose
        ),
    }