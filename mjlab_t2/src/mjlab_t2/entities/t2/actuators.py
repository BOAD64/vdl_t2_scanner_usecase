"""
Configs taken from booster_train and booster_mjlab
"""
import math
from dataclasses import dataclass, field

from mujoco._structs import MjModel
from mujoco_warp._src.types import Data as Data, Model as Model
import torch

from mjlab.actuator import IdealPdActuator, IdealPdActuatorCfg, ActuatorCmd
from mjlab.actuator.pd_actuator import pd_torque

# -- ACTUATOR LOGIC --
@dataclass(kw_only=True, frozen=True)
class BoosterMotorSpec:
    armature: float
    """Motor inertia felt at the joint. Stiffness and damping are calculated from it."""
    effort_limit: float
    """Max allowed torque before joint velocity reaches knee_point_velocity"""
    velocity_limit: float
    """The point in the velocity curve where torque hits 0. (end of slope)"""
    knee_point_velocity: float
    """In the velocity curve, the knee point is where torque starts to slope down"""
    natural_freq: float = 10
    """Used for calculating stiffness and damping"""
    damping_ratio: float = 2
    """Used for calculating damping"""


@dataclass(kw_only=True)
class BoosterActuatorCfg(IdealPdActuatorCfg):
    r"""
    Copy of Booster Train custom actuator, Mjlab IdealPdActuatorCfg is nearly identical to IsaacLab DelayedPDActuatorCfg
    both use the same formulas:
        torque = stiffness * (pos_target - pos) + damping * (vel_target - vel) + effort_target
        torque = clip(torque, -effort_limit, effort_limit)

    what booster train has (and this tries to replicate):

         torque |
    effort_limit|___________knee_point_velocity
                |           \
                |            \
                |_____________\________________
                0        velocity_limit    velocity
    """
    # holds the data
    motor_spec: BoosterMotorSpec
    
    # must be set with natural_freq and damping_ratio
    stiffness: float = field(init=False)
    damping: float = field(init=False)
    
    # used in BoosterActuator, set by motor_spec spec
    velocity_limit: float = field(init=False)
    knee_point_velocity: float = field(init=False)

    def __post_init__(self) -> None:
        # get data from spec
        self.armature = self.motor_spec.armature
        self.effort_limit = self.motor_spec.effort_limit
        self.velocity_limit = self.motor_spec.velocity_limit
        self.knee_point_velocity = self.motor_spec.knee_point_velocity

        # TODO: copy booster train better. make items optional
        # Simplified actuator. The curve must be present and everything must be set. For a more proper solution look to Booster Train.
        joints = self.target_names_expr
        assert self.armature, f"{joints}: armature not set"
        assert math.isfinite(self.effort_limit), f"{joints}: effort_limit not set"
        assert self.velocity_limit, f"{joints}: velocity_limit not set"
        assert self.knee_point_velocity, f"{joints}: knee_point_velocity not set"

        # Taken directly from Booster Train
        self.stiffness = self.armature * (2 * math.pi * self.motor_spec.natural_freq)**2
        self.damping = 2 * self.motor_spec.damping_ratio * self.armature * (2 * math.pi * self.motor_spec.natural_freq)

        # last so mjlab can validate
        super().__post_init__()

    def build(self, entity, target_ids, target_names):
        return BoosterActuator(self, entity, target_ids, target_names)


class BoosterActuator(IdealPdActuator[BoosterActuatorCfg]):
    # pattern learned from mjlab/actuator/dc_actuator.py
    param_names = (
        *IdealPdActuator.param_names,
        "velocity_limit",
        "knee_point_velocity",
    )

    def initialize(self, mj_model: MjModel, model: Model, data: Data, device: str) -> None:
        super().initialize(mj_model, model, data, device)

        num_envs = data.nworld
        num_joints = len(self._target_names)

        self.velocity_limit = torch.full(
            (num_envs, num_joints), 
            self.cfg.velocity_limit,
            dtype=torch.float,
            device=device,
        )
        self.knee_point_velocity = torch.full(
            (num_envs, num_joints),
            self.cfg.knee_point_velocity,
            dtype=torch.float,
            device=device,
        )

    @staticmethod
    def control_law(params: dict[str, torch.Tensor], cmd: ActuatorCmd) -> torch.Tensor:
        torque = pd_torque(params["stiffness"], params["damping"], cmd)
        velocity_limit = params["velocity_limit"]
        max_torque = params["force_limit"] # random renaming in IdealPdActuator from effort_limit to force_limit
        knee_point_velocity = params["knee_point_velocity"]
        joint_vel_abs = cmd.vel.abs()

        # Booster Train, first computes the linear slope, then clamps it with this:
        # - slope does not start at knee_point, it is larger before knee point, so clamp it to max_torque. 
        #   When velocity == knee_point_velocity: slope(at velocity) == max_torque
        # - slope continues past vel == velocity_limit into negative, clamp to 0.0 (no torque allowed)
        slope_width = (velocity_limit - knee_point_velocity).clamp(min=1e-6)
        slope_linear = max_torque * (velocity_limit - joint_vel_abs) / slope_width
        max_effort = slope_linear.clamp(min=0.0).clamp(max=max_torque)

        return torch.clamp(torque, min=-max_effort, max=max_effort)


# -- PARALLEL ACTUATOR LOGIC --
@dataclass(kw_only=True, frozen=True)
class BoosterMotorParaSpec:
    effort_ratio: tuple[float, float]
    velocity_ratio: tuple[float, float]
    armature_ratio: tuple[float, float]
    knee_point_velocity_ratio: tuple[float, float] = (1.0, 1.0)


def get_para_motor_spec (base_spec: BoosterMotorSpec, para_spec, serial_index: int) -> BoosterMotorSpec:
    """
    serial_index 0 = pitch, 1 = roll
    booster deploy uses deliberate different damping:
    waist = 2.754549 (booster train as copied uses pitch = 7.944818, roll = 10.537990)
    ankle = 2.754549 (booster train as copied uses pitch = 7.216939, roll = 2.681282)
    """
    return BoosterMotorSpec(
        armature=para_spec.armature_ratio[serial_index] * base_spec.armature,
        effort_limit=para_spec.effort_ratio[serial_index] * base_spec.effort_limit,
        velocity_limit=para_spec.velocity_ratio[serial_index] * base_spec.velocity_limit,
        knee_point_velocity=para_spec.knee_point_velocity_ratio[serial_index] * base_spec.knee_point_velocity,
        natural_freq=base_spec.natural_freq,
        damping_ratio=base_spec.damping_ratio
    )


# -- CONSTANTS --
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