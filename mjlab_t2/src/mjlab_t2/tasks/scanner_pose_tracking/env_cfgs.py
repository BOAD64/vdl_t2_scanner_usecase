from mjlab.envs import ManagerBasedRlEnvCfg
from mjlab_t2.base_env import get_base_env

def get_scanner_pose_tracking_env(play: bool = False) -> ManagerBasedRlEnvCfg:
    cfg = get_base_env()
    return cfg