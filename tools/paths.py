# 出典: ~/Documents/develop/ac_kanachu_bus/tools/paths.py（CAR_NAME だけ変更）
import os
import shutil
from pathlib import Path

WORK = Path(__file__).resolve().parent.parent
CAR_NAME = "dash_emperor"
BUILD = WORK / "build" / CAR_NAME
BLENDER = (os.environ.get("BLENDER") or shutil.which("blender")
           or "/Applications/Blender.app/Contents/MacOS/Blender")
