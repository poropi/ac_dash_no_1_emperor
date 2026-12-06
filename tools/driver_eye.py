"""運転手のモデルの目とヘルメットの中心（座った姿勢、kn5 = 車の座標）を出す。

  python3 tools/driver_eye.py --kn5 build/driver/dash_emperor_driver.kn5 --knh build/dash_emperor/driver_base_pos.knh

出典: ~/Documents/develop/ac_kanachu_bus/tools/driver_eye.py。バスの運転士は顔のテクスチャの瞳の画素から目を求めたが、
このレーサーは顔を作っていない（ヘルメットとバイザー。design/driver/report.md）ので、ヘルメットから目を決める:
 - ヘルメットの中心 = 頭の骨の子 DRIVER:HELMET（_SUBn を全部）の頂点の外接箱の中心（03b の report の「帽体の外接箱中心」と同じ取り方）。
 - 目 = ヘルメットの中心から、頭の骨のローカル（AC の軸: Y 上・Z 前。driver_skeleton.AC_AXES_BONES）で EYE_IN_HELMET だけずらした点。
   値は tools/cockpit_points.py（運転席の作者の「目は球の中心より前へ 86 mm、上へ 28 mm」）。
car.ini の DRIVEREYES は運転席の作者の DRIVER_EYE のまま（validate が主 kn5 の空と照らす）。座った姿勢（driver_pose）は
肩を作者の肩の点に置いたうえで頭を動かしてモデルの目をそこに置くので、ここで出す目と DRIVEREYES の距離が、その合い具合になる。
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import driver_posed  # noqa: E402
import kn5io  # noqa: E402
from cockpit_points import EYE_IN_HELMET as _EYE_IN_HELMET  # noqa: E402
from driver_skeleton import HEAD_MESHES  # noqa: E402

HEAD_BONE = "DRIVER:RIG_Head"
HELMET = HEAD_MESHES[0]                     # DRIVER:HELMET
EYE_IN_HELMET = np.array(_EYE_IN_HELMET)   # ヘルメットの中心から目へ（頭の骨のローカル、kn5 の向き: y 上・z 前。cockpit_points）


def helmet_local_center(k):
    """頭の骨のローカル座標での、ヘルメット（HELMET とその _SUBn）の頂点の外接箱の中心。"""
    head = next(n for n in kn5io.walk(k.root) if n.name == HEAD_BONE)
    pts = []
    for c in head.children:
        if c.name != HELMET:
            continue
        nodes = [c] if c.cls == 2 else [s for s in c.children if s.cls == 2]
        M = np.eye(4) if c.cls == 2 else np.array(c.matrix, dtype=float).reshape(4, 4)
        for s in nodes:
            v = np.frombuffer(s.vertices, "<f4").reshape(-1, 11)[:, :3].astype(float)
            pts.append((np.c_[v, np.ones(len(v))] @ M)[:, :3])
    if not pts:
        raise ValueError("ヘルメット（%s）が頭の骨の下に無い" % HELMET)
    p = np.vstack(pts)
    return (p.min(0) + p.max(0)) / 2


def eye_offset(k):
    """頭の骨の原点からモデルの目へのずれ（頭の骨のローカル = AC の軸なのでレストの世界の向き）。driver_pose.solve_seated に渡す。"""
    return helmet_local_center(k) + EYE_IN_HELMET


def helmet_center(k, W):
    """座った姿勢（W: 骨の世界行列、行ベクトル規約）のヘルメットの中心（kn5 座標）。"""
    return (np.r_[helmet_local_center(k), 1.0] @ np.asarray(W[HEAD_BONE]))[:3]


def model_eye(k, W):
    """座った姿勢のモデルの目（kn5 座標）。"""
    return (np.r_[eye_offset(k), 1.0] @ np.asarray(W[HEAD_BONE]))[:3]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kn5", required=True)
    ap.add_argument("--knh", required=True)
    a = ap.parse_args()
    k, W = kn5io.read(a.kn5), driver_posed.seated_worlds(a.knh)
    print(json.dumps({"eye": [round(float(x), 4) for x in model_eye(k, W)],
                      "helmet_center": [round(float(x), 4) for x in helmet_center(k, W)]}, ensure_ascii=False))


if __name__ == "__main__":
    main()
