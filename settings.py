"""Local configuration for the simulator host. No tokens or network addresses."""

import os
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent
GENIE = Path(os.environ.get("GENIESIM_ROOT", ROOT.parent / "genie_sim")).expanduser().resolve()
CONTAINER = os.environ.get("GENIESIM_CONTAINER", "geniesim3")
CONTAINER_USER = os.environ.get("GENIESIM_USER", "isaac-sim")
for name in (CONTAINER, CONTAINER_USER):
    if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.-]*", name):
        raise ValueError("Check GENIESIM_CONTAINER and GENIESIM_USER")
PACKAGE = GENIE / "source/geniesim_benchmark/src/geniesim_benchmark"
URDF = PACKAGE / "app/robot_cfg/G2_omnipicker/G2_omnipicker.urdf"
TASK = "g2op_manip_place_block_into_box"
