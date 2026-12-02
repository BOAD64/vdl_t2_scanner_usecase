
import copy

from mjlab.envs import ManagerBasedRlEnvCfg
from mjlab.entity import EntityCfg
from mjlab.scene import SceneCfg
from mjlab.sim import MujocoCfg, SimulationCfg
from mjlab.terrains import TerrainEntityCfg
from mjlab.managers.observation_manager import ObservationGroupCfg
from mjlab_t2.entities.t2 import get_t2_cfg, DEFAULT_NAME
from .base_terms import (
    BASE_OBSERVATIONS,
    BASE_TERMINATIONS,
    GENERIC_CRITIC_OBSERVATIONS,
    get_full_body_actions,
)

def get_base_env(
        play: bool = False,
        t2_hands: bool = False,
        custom_t2: EntityCfg | None = None,
    ) -> ManagerBasedRlEnvCfg:
    """Base Environment for a flat plane world with one T2 and default mdp terms. Needs to be completed by adding complete mdp:
    - event (reset, no domain randomization)
    - observation (already has booster_deploy actor observations)
    - action 
    - termination
    - commands (optional)
    - curriculum (optional)
    - metrics (optional)

    Args:
        t2_hands: load a t2 entity with or without hands.
        custom_t2: Use a modified t2 entity config. all t2 names, joints, sensors still required.
            disables t2_hands flag.
            Main purpose: custom hands, externally mounted hardware.
    """

    robot : EntityCfg
    if custom_t2:
        raise NotImplementedError("custom_t2 is not supported yet")
    else:
        robot = get_t2_cfg(t2_hands)
    
    # deepcopy to make deterministic on rebuilds, makes unique instead of by reference.
    terminations = copy.deepcopy(BASE_TERMINATIONS)
    if play: terminations.pop("time_out")

    return ManagerBasedRlEnvCfg(
        scene=SceneCfg(
            terrain=TerrainEntityCfg(terrain_type="plane"), 
            num_envs=1,
            entities={DEFAULT_NAME: robot}
        ),
        sim=SimulationCfg(
            nconmax=35,
            njmax=250,
            mujoco=MujocoCfg(
                timestep=0.005,
                iterations=10,
                ls_iterations=20,
            ),
        ),
        decimation=4,
        episode_length_s=10.0,
        terminations= terminations,
        observations={
            "actor": ObservationGroupCfg(
                terms=copy.deepcopy(BASE_OBSERVATIONS),
                enable_corruption=True,
                nan_policy="warn",
            ),
            "critic": ObservationGroupCfg(
                terms=copy.deepcopy({
                    **BASE_OBSERVATIONS,
                    **GENERIC_CRITIC_OBSERVATIONS,
                }),
                enable_corruption=False,
                nan_policy="warn",
            ),
        },
        actions=get_full_body_actions(robot)
    )


# Debug just like t2_cfg.py. Simulates uv run play <task> --agent zero.
if __name__ == "__main__":
    import sys
    import torch
    from mjlab.envs import ManagerBasedRlEnv
    from mjlab.rl import RslRlVecEnvWrapper
    from mjlab.viewer import NativeMujocoViewer

    # taken from mjlab/scripts/play
    device = "cuda:0" if torch.cuda.is_available() else "cpu"

    cfg = get_base_env(play=True)
    env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device=device))

    # taken from mjlab/scripts/play
    shape : tuple[int, ...] = env.unwrapped.action_space.shape
    zero_policy = lambda obs: torch.zeros(shape, device=env.unwrapped.device)

    NativeMujocoViewer(env=env, policy=zero_policy).run()
    env.close()