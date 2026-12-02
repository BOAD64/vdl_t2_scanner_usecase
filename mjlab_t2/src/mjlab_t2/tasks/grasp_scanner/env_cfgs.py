from mjlab.envs import ManagerBasedRlEnvCfg
from mjlab.sim import MujocoCfg, SimulationCfg
from mjlab.scene import SceneCfg
from mjlab.terrains import TerrainEntityCfg

scene_cfg = SceneCfg(
    num_envs=4096,
    env_spacing=2.0,
    terrain=TerrainEntityCfg(terrain_type="plane"),
    entities={},
)

# Target of 50 updates per second, so timestep = 1.0 s / 50 ups / 4 decimation = 0.005 s
cfg = ManagerBasedRlEnvCfg(
    decimation=4,   
    episode_length_s=20.0,
    scene=scene_cfg,        
    sim=SimulationCfg(
        nconmax=35,
        njmax=1500,
        mujoco=MujocoCfg(
            timestep=0.005,
        ),
    ),
    observations={},
    actions={},
    rewards={},
    terminations={},
    events={},
    commands={},
    curriculum={},
    metrics={},
)
