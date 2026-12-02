"""
Both meshes and xml are from booster_assets git. 

In that git you can also find:
- the other booster robots
- t2 with more hand models (vdl's t2 has the revo2)
- urdf files
- motions (a single dance for the T2)
- xml (mjcf) files with parallel joints accurately modeled (worsens training, do not use)

The files for t2 and t2_hands in this repo are open to modification, hence the copy rather then reference to original booster_asset file paths.
"""

from .t2_cfg import get_t2_cfg, get_action_scale
from .constants import DEFAULT_NAME
