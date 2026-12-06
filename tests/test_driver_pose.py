"""座った姿勢（tools/driver_pose.py）。最小の運転手（tests/fixtures/make_mini_driver.py）と本物の運転手の両方で解く。
出典: ~/Documents/develop/ac_kanachu_bus/tests/test_driver_pose.py（腰・上体・脚の決め方をこの車に合わせて書き直した）"""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

import cockpit_points as cp
import driver_eye
import driver_pose as dp
import kn5io
import knh
import paths
from cockpit_points import DRIVER_HIP_BONE as HIP_BONE
from driver_skeleton import AC_AXES_BONES, BONES

ROOT = Path(__file__).resolve().parent.parent
COCKPIT = cp.driver_cockpit()
REAL_BLEND = ROOT / "design/driver/dash_emperor_driver.blend"
pytestmark = pytest.mark.skipif(not (paths.BLENDER and Path(paths.BLENDER).exists()), reason="Blender not found")


def _export(tmp, blend):
    kn5 = tmp / (blend.stem + ".kn5")
    subprocess.run([paths.BLENDER, "-b", str(blend), "--python", str(ROOT / "tools/driver_to_kn5.py"), "--", "--out", str(kn5)],
                   capture_output=True, text=True)
    assert kn5.exists()
    return kn5


@pytest.fixture(scope="module", params=["fixture", "real"])
def solved(request, tmp_path_factory):
    tmp = tmp_path_factory.mktemp("pose")
    if request.param == "real":
        if not REAL_BLEND.exists():
            pytest.skip("本物のモデルが無い")
        kn5 = _export(tmp, REAL_BLEND)
    else:
        blend = tmp / "mini.blend"
        subprocess.run([paths.BLENDER, "-b", "--python", str(ROOT / "tests/fixtures/make_mini_driver.py"), "--", str(blend)],
                       capture_output=True, text=True)
        kn5 = _export(tmp, blend)
    rest, eye_local, toe = dp.load_driver(kn5)
    report = {}
    local = dp.solve_seated(rest, COCKPIT, eye_local, report=report, toe=toe)
    return rest, local, report, kn5, eye_local, toe


def dist_to_grip_circle(p):
    """点 p と握りの円（手のひらの中心の目標が乗る円 = dp.grip_circle）の距離。"""
    c, n, r = dp.grip_circle(COCKPIT)
    d = p - c
    off = float(np.dot(d, n))
    return float(np.hypot(np.linalg.norm(d - off * n) - r, off))


def is_real(kn5):
    return Path(kn5).stem == "dash_emperor_driver"


def test_seated_pose_constraints(solved):
    rest, local, report, kn5, _, _ = solved
    W = dp.fk(local)
    # 拡大なし: どの行列も 3x3 が直交（行列式 +1）
    for n, m in local.items():
        R = np.asarray(m)[:3, :3]
        assert np.allclose(R @ R.T, np.eye(3), atol=1e-4), n
        assert np.linalg.det(R) == pytest.approx(1.0, abs=1e-4), n
    # 置き場の骨（03c・04b とも RIG_Center）は DRIVER_HIP（平行移動だけ）。RIG_Center は回さない
    assert np.allclose(W[HIP_BONE][3, :3], cp.DRIVER_HIP, atol=1e-6)
    assert np.allclose(W[dp.CENTER][:3, :3], dp.fk(rest)[dp.CENTER][:3, :3], atol=1e-9)
    # 肩の関節の中点は取付点 shoulder（本物。骨組みだけの模型は背骨の長さが違うので届く所まで）、モデルの目は取付点 eye（DRIVER_EYE）
    shoulders = (W["DRIVER:RIG_Arm_L"][3, :3] + W["DRIVER:RIG_Arm_R"][3, :3]) / 2
    if is_real(kn5):
        # 04b（案 A）の肩は背骨が伸び切った点（作者の着座は RIG_Hips・RIG_Cest とも 30° の一直線）。solve_spine は伸び切りの手前
        # 1e-6 m で止めるので、その分（約 1 µm）だけ届かないのは許す
        assert np.allclose(shoulders, COCKPIT["shoulder"], atol=2e-6) and report["shoulder_miss_m"] == pytest.approx(0, abs=2e-6)
    else:
        assert np.linalg.norm(shoulders - COCKPIT["shoulder"]) == pytest.approx(report["shoulder_miss_m"], abs=1e-6)
    k = kn5io.read(str(kn5))
    assert np.allclose(driver_eye.model_eye(k, W), cp.DRIVER_EYE, atol=1e-6)
    # 首・頭の世界の回転は単位行列（AC が [HEAD_MOVEMENT] で回す首の軸が鉛直のまま）
    for b in ("DRIVER:RIG_Nek", "DRIVER:RIG_Head"):
        assert np.allclose(W[b][:3, :3], np.eye(3), atol=1e-6), b
    bends = dp.elbow_bends(W)
    assert min(bends.values()) >= 15.0, bends
    palms = {a: dp.palm_center(W, a) for a in "LR"}
    hands = {a: dist_to_grip_circle(palms[a]) for a in "LR"}
    assert max(hands.values()) <= 0.02, hands
    assert 90.0 <= report["grip_deg"] <= dp.GRIP_MAX_DEG
    assert palms["L"][0] > 0.1 and palms["R"][0] < -0.1             # 左手は運転手の左（+x）、右手は右
    if is_real(kn5):
        # 本物: 骨盤で後ろへ寝かせ、胸で前へ曲げる（背骨を反らさない）。首 -> 頭の長さはほぼ同じ（5 mm 以内）
        # （03b の取付点では −108°・+70° で、.blend のフレーム 2 と同じ。04b（案 A）では −30.1°・+0.2° でほぼ一直線）
        a, b = report["spine_deg"]
        assert a < 0 < b, (a, b)
        assert abs(report["neck_stretch_m"]) < 0.005
        # ヘルメットの中心 = DRIVER_EYE − EYE_IN_HELMET（頭は AC の軸のまま）
        assert np.allclose(driver_eye.helmet_center(k, W), np.array(cp.DRIVER_EYE) - cp.EYE_IN_HELMET, atol=1e-6)
    print("握り角 %.0f 度、背骨 %s 度、首の伸び %+.4f m、肘の曲げ L %.1f R %.1f 度、手のひら-握りの円 L %.4f R %.4f m、ヘルメット %s"
          % (report["grip_deg"], np.round(report["spine_deg"], 1), report["neck_stretch_m"], bends["L"], bends["R"],
             hands["L"], hands["R"], np.round(driver_eye.helmet_center(k, W), 4)))


def test_fingers_curled_by_grip_json(solved):
    """指の骨（両手）の親からの相対の 3x3 = driver_grip_fingers.json の回転 @ レスト。平行移動はレストのまま。"""
    rest, local, _, _, _, _ = solved
    deltas = dp.load_grip_fingers()
    for a in "LR":
        fingers = dp.finger_bones(a)
        assert len(fingers) == 15, (a, fingers)
        curled = 0
        for n in fingers:
            want = deltas[n] @ np.asarray(rest[n])[:3, :3]
            assert np.allclose(np.asarray(local[n])[:3, :3], want, atol=1e-5), n
            assert np.allclose(np.asarray(local[n])[3, :3], np.asarray(rest[n])[3, :3], atol=1e-6), n
            curled += np.degrees(np.arccos(np.clip((np.trace(deltas[n]) - 1) / 2, -1, 1))) > 10.0
        assert curled >= 12, (a, curled)                 # 曲げが入っている


def test_grip_json_matches_skeleton():
    doc = json.loads(dp.GRIP_FINGERS_JSON.read_text(encoding="utf-8"))
    assert doc["action"] == "Emperor | A pose and seated grip" and doc["frame"] == 2
    deltas = dp.load_grip_fingers()
    assert set(deltas) == set(dp.finger_bones("L")) | set(dp.finger_bones("R"))
    for n, d in deltas.items():
        assert np.allclose(d @ d.T, np.eye(3), atol=1e-5) and np.linalg.det(d) == pytest.approx(1.0, abs=1e-5), n


def test_feet_on_pedals(solved):
    """脚は運転席の作者の着座（cockpit_points.DRIVER_KNEE・DRIVER_ANKLE・DRIVER_BALL = design/driver/renders/fit_measurements.json の
    bone_heads_world）へ解く。本物のモデルは股（RIG_Leg）・膝（RIG_Shin）・足首（RIG_Hill）・母指球（RIG_Foot）が作者の位置と 5 mm 以内
    （2026-11-29 まで爪先を踏面へ解いていて、膝が 61〜62 mm 高かった）。作者は靴底の点（driver_pose.SOLE_REST）を踏み面の中央に置いたので、
    座った足で動かした靴底の点が踏み面の中央（左足 = クラッチ、右足 = アクセル）と 1 mm 以内。骨の長さが違う模型は、足首が届く（legs_on_pedals）だけを見る。"""
    _, local, report, kn5, _, _ = solved
    assert report["legs_on_pedals"] is True
    if not is_real(kn5):
        return
    import json
    author = json.loads((ROOT / "design/driver/renders/fit_measurements.json").read_text())["bone_heads_world"]
    W = dp.fk(local)
    for n in ("RIG_Leg_L", "RIG_Shin_L", "RIG_Hill_L", "RIG_Foot_L", "RIG_Leg_R", "RIG_Shin_R", "RIG_Hill_R", "RIG_Foot_R"):
        bx, by, bz = author["DRIVER:" + n]
        assert np.linalg.norm(W["DRIVER:" + n][3, :3] - np.array(cp.kn5(bx, by, bz))) <= 0.005, n
    W0 = dp.fk(dp.rest_from_kn5(kn5))
    for a, ped in (("L", cp.PEDAL_CLUTCH), ("R", cp.PEDAL_THROTTLE)):
        h = "DRIVER:RIG_Hill_" + a
        M = np.linalg.inv(np.asarray(W0[h])) @ np.asarray(W[h])          # レストの世界 -> 座った世界（行ベクトル規約）
        sole = (np.r_[dp.SOLE_REST[a], 1.0] @ M)[:3]
        assert np.linalg.norm(sole - np.array(ped)) <= 0.001, (a, sole, ped)


def test_knh_roundtrip(solved, tmp_path):
    _, local, _, _, _, _ = solved
    out = tmp_path / "driver_base_pos.knh"
    knh.write(dp.to_knh(local), out)
    nodes = {k.name: k for k in knh.walk(knh.read(out))}
    assert set(nodes) == {n for n, _ in BONES}
    for n, _ in BONES:
        assert np.allclose(np.array(nodes[n].matrix).reshape(4, 4), local[n], atol=1e-6)


def test_cli(solved, tmp_path):
    _, local, _, kn5, _, _ = solved
    out = tmp_path / "x" / "driver_base_pos.knh"
    r = subprocess.run([sys.executable, str(ROOT / "tools/driver_pose.py"), "--kn5", str(kn5), "--out", str(out)],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    nodes = {k.name: np.array(k.matrix).reshape(4, 4) for k in knh.walk(knh.read(out))}
    assert all(np.allclose(nodes[n], local[n], atol=1e-5) for n, _ in BONES)   # 既定の取付点は cockpit_points


def test_unreachable_wheel_fails(solved, tmp_path):
    rest, _, _, kn5, eye_local, toe = solved
    far = dict(COCKPIT)
    far["wheel_center"] = [COCKPIT["wheel_center"][0], COCKPIT["wheel_center"][1], COCKPIT["wheel_center"][2] + 0.5]
    with pytest.raises(dp.UnreachableError):
        dp.solve_seated(rest, far, eye_local, toe=toe)
    cj, out = tmp_path / "far.json", tmp_path / "x.knh"
    cj.write_text(json.dumps(far), encoding="utf-8")
    r = subprocess.run([sys.executable, str(ROOT / "tools/driver_pose.py"), "--kn5", str(kn5), "--cockpit", str(cj),
                        "--out", str(out)], capture_output=True, text=True)
    assert r.returncode != 0 and "届かない" in r.stderr
    assert not out.exists()


def test_hip_moves_with_cockpit_points(solved):
    """置き場の骨の位置は取付点 hip だけで決まる（DRIVER_HIP を直せば体ごと動く）。"""
    rest, local, _, _, eye_local, toe = solved
    moved = dict(COCKPIT)
    moved["hip"] = list(np.array(COCKPIT["hip"]) + [0.0, 0.01, -0.02])
    W = dp.fk(dp.solve_seated(rest, moved, eye_local, toe=toe))
    assert np.allclose(W[HIP_BONE][3, :3], moved["hip"], atol=1e-6)


def test_cockpit_points_shape():
    c = COCKPIT
    for key in ("hip", "shoulder", "eye", "wheel_center", "wheel_axis", "pedal_left", "pedal_right"):
        assert len(c[key]) == 3, key
    assert c["hip"] == list(cp.DRIVER_HIP) and HIP_BONE in {n for n, _ in BONES}
    assert c["rim_radius"] == 0.1617 and 0.010 <= c["rim_tube_radius"] <= 0.020
    n, wc, e = np.array(c["wheel_axis"]), np.array(c["wheel_center"]), np.array(c["eye"])
    assert np.linalg.norm(n) == pytest.approx(1.0, abs=1e-3) and np.dot(n, wc - e) > 0      # 軸は運転手から遠ざかる向き
    assert c["pedal_left"][0] > 0 > c["pedal_right"][0]              # 左足（+x）がクラッチ、右足（−x）がアクセル
    assert set(AC_AXES_BONES) == {"DRIVER:RIG_Cest", "DRIVER:RIG_Nek", "DRIVER:RIG_Head"}
