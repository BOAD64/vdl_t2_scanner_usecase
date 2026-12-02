from mjlab.tasks.registry import register_mjlab_task

from .env_cfgs import get_scanner_pose_tracking_env

# register_mjlab_task(
#     task_id="scanner_pose_tracking",
#     env_cfg=get_scanner_pose_tracking_env(),
#     play_env_cfg=get_scanner_pose_tracking_env(play=True),
#     rl_cfg=
# )