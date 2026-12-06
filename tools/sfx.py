"""sfx/: dash_emperor.bank と GUIDs.txt を置く。出典: ~/Documents/develop/ac_kanachu_bus/tools/sfx.py

tools/fmod_build.py が audio/build/ に作った自作の bank と GUIDs.txt をそのまま写す。
bank は Pixabay の録音（design/sound/samples.md の「素材」）を加工したエンジン音から FMOD Studio 1.08.12 で作ったもの。
作り直し方: python3 -B design/sound/scripts/build_samples.py → python3 tools/fmod_build.py all（ゲーム PC で build）。
"""
import argparse
import shutil
from pathlib import Path

import paths

OWN = paths.WORK / "audio" / "build"


def build(out=None):
    out = Path(out or paths.BUILD)
    dst = out / "sfx"
    dst.mkdir(parents=True, exist_ok=True)
    for f in (paths.CAR_NAME + ".bank", "GUIDs.txt"):
        if not (OWN / f).exists():
            raise FileNotFoundError("audio/build/%s が無い。python3 tools/fmod_build.py all で作る" % f)
        shutil.copyfile(OWN / f, dst / f)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(paths.BUILD))
    build(ap.parse_args().out)
