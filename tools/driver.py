#!/usr/bin/env python3
"""運転手の一式を作る入口（自作の運転手 design/driver/dash_emperor_driver.blend）。

  driver.build(out_car, out_driver_dir) -> 座らせた結果の辞書
    out_driver_dir/dash_emperor_driver.kn5  … .blend から（Blender、tools/driver_to_kn5.py）。首の部品は座った姿勢の形に曲げる
                                              （driver_pose.bake_neck）。AC では content/driver/ に置く
    out_car/driver_base_pos.knh             … 座った姿勢（tools/driver_pose.py。届かなければ失敗する）
    out_car/animations/steer.ksanim         … ハンドルを回す腕（tools/driver_steer.py）
    out_car/data/driver3d.ini               … driver3d_ini() の文字列

取付点（腰・肩・目・ハンドル・リム・スポーク・ペダル）と、下がる側の手が握っていられる片側の角度（cockpit_points.GRIP_DOWN_DEG）は
tools/cockpit_points.py から読む。driver3d.ini の LOCK と steer.ksanim の動きの範囲は、車のハンドルが回る片側の角度
（tools/physics.py の PHYS["steer_lock_wheel"] = 270、car.ini の STEER_LOCK）。手は持ち替えながら全範囲でハンドルを握る（tools/driver_steer.py）。
使い方: python3 tools/driver.py --car build/dash_emperor --driver-dir build/driver
出典: ~/Documents/develop/ac_kanachu_bus/tools/driver.py（名前・取付点の読み先・変速の値を変更）
"""
import argparse
import subprocess
import sys
from pathlib import Path

import numpy as np

import cockpit_points
import driver_eye
import driver_pose
import driver_steer
import kn5io
import knh
import ksanim
import paths
import physics

ROOT = paths.WORK
# 運転手の .blend はここ 1 か所（帯の別案 design/driver/variants/side_width/dash_emperor_driver.blend を使うときもここだけを替える）
BLEND = ROOT / "design" / "driver" / "dash_emperor_driver.blend"
DRIVER_NAME = "dash_emperor_driver"
# steer.ksanim の動きの範囲 = driver3d.ini の [STEER_ANIMATION] LOCK（片側の角度、度）。コマ 0〜最後が +LOCK〜−LOCK。
# 車のハンドルが回る片側の角度（PHYS["steer_lock_wheel"] = 270、car.ini の STEER_LOCK）と同じにする。
# 2026-11-29 の試走 susp_drift_20261129_203116（LOCK=40）で、AC は LOCK を超えた角度でコマを端で止めず、2·LOCK（80°）ごとに
# ±LOCK の範囲へ戻すように再生した（ハンドル +90° で手は約 +10°、+270° で約 +30°、−270° で約 −30° の姿勢。cmp_steer_eyedown_pose.png）。
# そのため LOCK を全範囲にし、全範囲を持ち替え（片手が離れて握り直す）でつなぐ（2026-11-29 までは ±40° の外を ±40° の姿勢で止めていた）。
STEER_ANIM_LOCK_DEG = float(physics.PHYS["steer_lock_wheel"])
LOCK_DEG = STEER_ANIM_LOCK_DEG                  # 互換の名前（driver3d.ini の LOCK）
# 下がる側の手が握っていられる片側の角度（度）。その先は持ち替える（tools/cockpit_points.py の説明）。
GRIP_DOWN_DEG = cockpit_points.GRIP_DOWN_DEG
# コマ数: 1 コマ 1°（2·270 + 1 = 541）。持ち替えの手の動きがコマの間で粗くならない。
# 大きさは 56 本 × 541 コマ × 40 B ≈ 1.2 MB（Kunos の ks_mazda_mx5_nd は 100 コマで 241 KB）。
FRAMES = driver_steer.frames_for(STEER_ANIM_LOCK_DEG)

# 変速の手の動き（時間はミリ秒）。2026-11-30 に自作の値へ（前の版は Kunos の ks_mazda_mx5_nd・HT81S と同じ 100・300・102・300）。
# 止まっている時間 STATIC_TIME は変速機の CHANGE_UP_TIME（100 ms）と同じ。シーケンシャルのレバーは短く引くだけなので、手を伸ばす
# POSITIVE 180・戻す NEGATIVE 220・切り替わりの BLEND 80（仮定）。動き出しの回転はシフトアップ（8,500 rpm）の 300 rpm 手前。
# INVERT_SHIFTING_HANDS=0 … 変速レバーは座席の右（design/cockpit/report.md）なので右手。
SHIFT = (("BLEND_TIME", 80), ("POSITIVE_TIME", 180), ("STATIC_TIME", 100), ("NEGATIVE_TIME", 220),
         ("PRELOAD_RPM", physics.PHYS["shift_up_rpm"] - 300), ("INVERT_SHIFTING_HANDS", 0))
# 運転席の視点で隠すもの: ヘルメット・バイザー・首（神奈中バス MOD の顔・髪・帽子・首と同じ考え）。ヘルメットとバイザーは 3 マテリアルなので
# 種類 1 の入れ物 + _SUBn（入れ物の名前で隠れる）。首の肌は骨で動くメッシュでは HIDE_OBJECT が効かないので、書き出しで頭の骨の
# 固定メッシュ DRIVER:NECK にしてある（driver_skeleton.NECK_MESH）。
HIDE = ("DRIVER:HELMET", "DRIVER:VISOR", "DRIVER:NECK")
# 頭の G による動き（AC 本体が driver3d.ini の [HEAD_MOVEMENT] を読み、DRIVER:RIG_Nek を回す）。神奈中バス MOD と同じ:
# 首の左右の傾き（ROLL）とうなずき（PITCH）は止め、カーブの方へ顔を向ける動き（YAW）だけ少し残す。FILTER は G のならし（0 は不可）。
HEAD = (("FILTER", 0.15), ("MAX_G", 0.3), ("ROLL_MAX_DEG", 0), ("PITCH_MAX_DEG", 0), ("YAW_MAX_DEG", 5))


def driver3d_ini(lock_deg: float = LOCK_DEG) -> str:
    lines = ["[MODEL]", "NAME=" + DRIVER_NAME, "POSITION=0,0,0", "",
             "[STEER_ANIMATION]", "NAME=steer.ksanim", "LOCK=%g" % lock_deg, "",
             "[SHIFT_ANIMATION]"] + ["%s=%s" % kv for kv in SHIFT] + [""]
    lines += ["[HEAD_MOVEMENT]"] + ["%s=%g" % kv for kv in HEAD] + [""]
    for i, n in enumerate(HIDE):
        lines += ["[HIDE_OBJECT_%d]" % i, "NAME=" + n, ""]
    return "\n".join(lines)


def export_kn5(out_kn5: Path, blend: Path = BLEND) -> None:
    out_kn5 = Path(out_kn5)
    out_kn5.parent.mkdir(parents=True, exist_ok=True)
    out_kn5.unlink(missing_ok=True)
    r = subprocess.run([str(paths.BLENDER), "-b", str(blend), "--python", str(ROOT / "tools/driver_to_kn5.py"), "--",
                        "--out", str(out_kn5)], capture_output=True, text=True)
    if r.returncode != 0 or not out_kn5.is_file():
        raise RuntimeError("運転手: kn5 の書き出しに失敗\n%s%s" % (r.stdout[-800:], r.stderr[-800:]))


def summary(kn5_path, seated, tracks, cockpit, lock_deg=LOCK_DEG, down_deg=GRIP_DOWN_DEG):
    """確かめる数値: 置き場の骨・RIG_Center の位置、ヘルメットの中心と目の位置（DRIVEREYES との距離）、
    コマ 0（+lock）・+down（下がる手を離す角度）・真ん中（0°）・−down・最後（−lock）の手のひらの中心と握りの円の距離、頂点数。"""
    import driver_posed
    k = kn5io.read(str(kn5_path))
    W = driver_pose.fk(seated)
    eye = np.array(cockpit["eye"], dtype=float)
    out = {"hip": W[driver_pose.HIP_BONE][3, :3].tolist(), "rig_center": W[driver_pose.CENTER][3, :3].tolist(),
           "rig_hips": W["DRIVER:RIG_Hips"][3, :3].tolist(),
           "helmet_center": driver_eye.helmet_center(k, W).tolist(), "model_eye": driver_eye.model_eye(k, W).tolist()}
    out["helmet_to_eye_m"] = float(np.linalg.norm(np.array(out["helmet_center"]) - eye))
    out["model_eye_to_eye_m"] = float(np.linalg.norm(np.array(out["model_eye"]) - eye))
    c, n, r = driver_pose.grip_circle(cockpit)

    def to_circle(p):
        d = p - c
        off = float(np.dot(d, n))
        return float(np.hypot(np.linalg.norm(d - off * n) - r, off))
    frames = len(next(iter(tracks.values())))
    fi = int(round((lock_deg - down_deg) / (2 * lock_deg) * (frames - 1)))           # +down のコマ
    for label, i in (("+%g" % lock_deg, 0), ("+%g" % down_deg, fi), ("0", frames // 2),
                     ("-%g" % down_deg, frames - 1 - fi), ("-%g" % lock_deg, frames - 1)):
        Wi = driver_posed.steer_worlds(tracks, i)
        out["palm_to_grip_circle_m " + label] = {a: to_circle(driver_pose.palm_center(Wi, a)) for a in "LR"}
    out["vertices"] = {n.name: len(n.vertices) // (76 if n.cls == 3 else 44) for n in kn5io.walk(k.root) if n.cls in (2, 3)}
    out["vertices_total"] = sum(out["vertices"].values())
    return out


def build(out_car: Path, out_driver_dir: Path, blend: Path = BLEND) -> dict:
    out_car, out_driver_dir = Path(out_car), Path(out_driver_dir)
    kn5 = out_driver_dir / (DRIVER_NAME + ".kn5")
    export_kn5(kn5, blend)
    rest, eye_local, toe = driver_pose.load_driver(kn5)
    cockpit = cockpit_points.driver_cockpit()
    rep = {}
    seated = driver_pose.solve_seated(rest, cockpit, eye_local, report=rep, toe=toe)
    k = driver_pose.bake_neck(kn5io.read(str(kn5)), rest, seated)       # 首の部品を座った姿勢の形に（襟から離れないように）
    tmp = kn5.with_suffix(".kn5.tmp")
    kn5io.write(k, tmp)
    tmp.replace(kn5)
    tracks = driver_steer.build_steer(seated, rest, cockpit, STEER_ANIM_LOCK_DEG, FRAMES, GRIP_DOWN_DEG)
    (out_car / "animations").mkdir(parents=True, exist_ok=True)
    (out_car / "data").mkdir(parents=True, exist_ok=True)
    knh.write(driver_pose.to_knh(seated), out_car / "driver_base_pos.knh")
    ksanim.write(tracks, out_car / "animations" / "steer.ksanim")
    (out_car / "data" / "driver3d.ini").write_text(driver3d_ini(STEER_ANIM_LOCK_DEG), encoding="utf8", newline="\n")
    return {**rep, **summary(kn5, seated, tracks, cockpit)}


if __name__ == "__main__":
    import json
    ap = argparse.ArgumentParser()
    ap.add_argument("--car", default=str(paths.BUILD))
    ap.add_argument("--driver-dir", default=str(paths.BUILD.parent / "driver"))
    ap.add_argument("--blend", default=str(BLEND))
    a = ap.parse_args()
    print(json.dumps(build(Path(a.car), Path(a.driver_dir), Path(a.blend)), ensure_ascii=False, default=float, indent=1))
    sys.exit(0)
