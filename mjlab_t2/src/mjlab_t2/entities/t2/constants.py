"""T2 constants: motor specs, actuator-to-joint mapping and policy joint order."""

import math

from .actuators import BoosterMotorSpec, BoosterMotorParaSpec, get_para_motor_spec

# -- SCENE --
DEFAULT_NAME = "robot"
"""Scene name for the T2: mjlab's prebuilt mdp terms default to this entity name when left empty."""

# -- MOTORS --
RPM2RADPS = 2 * math.pi / 60

# T2 motor specs from Booster Train.
B4522_35 = BoosterMotorSpec(
    effort_limit=22,
    velocity_limit=177 * RPM2RADPS,
    knee_point_velocity=122 * RPM2RADPS,
    armature=0.007209,
    natural_freq=8,
)
B6030_24 = BoosterMotorSpec(
    effort_limit=74,
    velocity_limit=224 * RPM2RADPS,
    knee_point_velocity=110 * RPM2RADPS,
    armature=0.017,
    natural_freq=8,
)
B6025_24 = BoosterMotorSpec(
    effort_limit=60,
    velocity_limit=227 * RPM2RADPS,
    knee_point_velocity=123 * RPM2RADPS,
    armature=0.0137,
    natural_freq=8,
)
B7629_22 = BoosterMotorSpec(
    effort_limit=135,
    velocity_limit=200 * RPM2RADPS,
    knee_point_velocity=59 * RPM2RADPS,
    armature=0.0281,
    natural_freq=8,
)
WAIST_PARA = BoosterMotorParaSpec(
    effort_ratio=(2.3, 2.4),
    velocity_ratio=(0.5, 0.4),
    armature_ratio=(2.884254, 3.825669),
    knee_point_velocity_ratio=(0.5, 0.4),
    # natural_freq=8,
)
ANKLE_PARA = BoosterMotorParaSpec(
    effort_ratio=(2.2, 1.2),
    velocity_ratio=(0.7, 1.0),
    armature_ratio=(2.620008, 0.9734019),
    knee_point_velocity_ratio=(0.7, 1.0),
    # natural_freq=8,
)


# -- ACTUATOR MAPPING --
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


# -- JOINT ORDER --

# HARD TO ACHIEVE, USE META DATA TO REWIRE IN DEPLOY STACK. COMMENTED HERE JUST IN CASE
# reason why talked about here: https://github.com/mujocolab/mjlab/issues/922
# can not preserve order in observation/action without onnx meta data going out of sync. 
# setting joint order requires onnx post fixing, for now its easier to not order at all, and rewire in deploy stack (based on accurate metadata)

## Taken from Booster Train, order can not be enforced in mj_spec. therefore observation and action are ordered manually
# T2_JOINT_ORDER: tuple[str, ...] = (
#     "aa_head_yaw_joint","head_pitch_joint",
#     "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_elbow_pitch_joint", "left_elbow_yaw_joint",
#     "left_wrist_pitch_joint", "left_wrist_yaw_joint", "left_wrist_roll_joint",
#     "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_elbow_pitch_joint", "right_elbow_yaw_joint",
#     "right_wrist_pitch_joint", "right_wrist_yaw_joint", "right_wrist_roll_joint",
#     "waist_pitch_joint", "waist_roll_joint", "waist_yaw_joint",
#     "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
#     "left_knee_pitch_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
#     "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
#     "right_knee_pitch_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
# )

## Hand joints added, order can not be enforced in mj_spec. therefore observation and action are ordered manually
# T2_HANDS_JOINT_ORDER: tuple[str, ...] = (
#     *T2_JOINT_ORDER,
#     "left_thumb_metacarpal_joint", "left_thumb_proximal_joint", "left_thumb_distal_joint",
#     "left_index_proximal_joint", "left_index_distal_joint",
#     "left_middle_proximal_joint", "left_middle_distal_joint",
#     "left_ring_proximal_joint", "left_ring_distal_joint",
#     "left_pinky_proximal_joint", "left_pinky_distal_joint",
#     "right_thumb_metacarpal_joint", "right_thumb_proximal_joint", "right_thumb_distal_joint",
#     "right_index_proximal_joint", "right_index_distal_joint",
#     "right_middle_proximal_joint", "right_middle_distal_joint",
#     "right_ring_proximal_joint", "right_ring_distal_joint",
#     "right_pinky_proximal_joint", "right_pinky_distal_joint",
# )

# Actual T2_HANDS_JOINT_ORDER when mj_spec gets compiled.
# "aa_head_yaw_joint",
# "head_pitch_joint",
# "left_shoulder_pitch_joint",
# "left_shoulder_roll_joint",
# "left_elbow_pitch_joint",
# "left_elbow_yaw_joint",
# "left_wrist_pitch_joint",
# "left_wrist_yaw_joint",
# "left_wrist_roll_joint",
# "left_thumb_metacarpal_joint",
# "left_thumb_proximal_joint",
# "left_thumb_distal_joint",
# "left_index_proximal_joint",
# "left_index_distal_joint",
# "left_middle_proximal_joint",
# "left_middle_distal_joint",
# "left_ring_proximal_joint",
# "left_ring_distal_joint",
# "left_pinky_proximal_joint",
# "left_pinky_distal_joint",
# "right_shoulder_pitch_joint",
# "right_shoulder_roll_joint",
# "right_elbow_pitch_joint",
# "right_elbow_yaw_joint",
# "right_wrist_pitch_joint",
# "right_wrist_yaw_joint",
# "right_wrist_roll_joint",
# "right_thumb_metacarpal_joint",
# "right_thumb_proximal_joint",
# "right_thumb_distal_joint",
# "right_index_proximal_joint",
# "right_index_distal_joint",
# "right_middle_proximal_joint",
# "right_middle_distal_joint",
# "right_ring_proximal_joint",
# "right_ring_distal_joint",
# "right_pinky_proximal_joint",
# "right_pinky_distal_joint",
# "waist_pitch_joint",
# "waist_roll_joint",
# "waist_yaw_joint",
# "left_hip_pitch_joint",
# "left_hip_roll_joint",
# "left_hip_yaw_joint",
# "left_knee_pitch_joint",
# "left_ankle_pitch_joint",
# "left_ankle_roll_joint",
# "right_hip_pitch_joint",
# "right_hip_roll_joint",
# "right_hip_yaw_joint",
# "right_knee_pitch_joint",
# "right_ankle_pitch_joint",
# "right_ankle_roll_joint",