"""ハンドルを回す腕の動き（tools/driver_steer.py）。出典: ~/Documents/develop/ac_kanachu_bus/tests/test_driver_steer.py
（取付点は cockpit_points。tools/driver.py が書く形 = 動きの範囲 270°・541 コマ（1 コマ 1°）・下がる側の手は
cockpit_points.GRIP_DOWN_DEG で離して持ち替える、を試す。持ち替えの計画は ±lock で両手が握るように立てるので、片側 90° のような
狭い範囲では立たない。2026-11-29 までの片側 90° の 101 コマの試しはやめた）

持ち替え（2026-11-29）: 片手が離れて別の位置を握り直す。手は「握る」（ハンドルと一緒に回る）・「滑らせる」（リムに載せたまま、ハンドルが
手の中を回る）・「離れる」の 3 つの状態を取る。決まり:
  - 片手は必ずリムに載っている（握るか滑らせる）。握っている手はハンドルと一緒に回る（ハンドルに対する位置が変わらない）。
  - 中立（0°）は座った姿勢（今までと同じ 9 時・3 時）。|θ| ≤ GRIP_DOWN_DEG では両手が握り、±lock では両手がリムに載る。
  - |θ| ≤ lock でどちらかの手が離れている角度は 25% 以下、1 回の離れは 30° 以内、持ち替えは片側 2〜3 回。
  - 動きはハンドルの角度だけで決まる（コマごとに座った姿勢から解く）。右へ切る側と左へ切る側は左右の鏡。
  - 隣り合うコマで手が跳ばない: 手のひらの中心の移動はハンドル 1° あたり JUMP_MM 以下（Kunos の離れた手の速さの最大 12.8 mm/° に合わせた）。
  - 腕は体（腿・膝・腹 BODY_GAP、胸 BODY_GAP）・反対の腕（ARMS_GAP）とすき間を保つ。運転席とのすき間は test_exterior_export が見る。
"""
import subprocess
from pathlib import Path

import numpy as np
import pytest

import cockpit_points as cp
import driver_pose as dp
import driver_steer as ds
import ksanim
import paths
import physics
from driver_skeleton import BONES

ROOT = Path(__file__).resolve().parent.parent
COCKPIT = cp.driver_cockpit()
REAL_BLEND = ROOT / "design/driver/dash_emperor_driver.blend"
LOCK = physics.PHYS["steer_lock_wheel"]
N = 541                     # コマ数（1 コマ 1°）。コマ i の角度は 270 − i、真ん中のコマ 270 が 0°
MID = 270
JUMP_MM = 13.0              # 隣り合うコマ（1 コマ = ハンドル 1°）の手のひらの中心の移動の上限 [mm/°]
BODY_GAP = 0.010            # 腕と腿・膝・腹（04b の合格の考え方）、手袋・前腕と胸 [m]
ARMS_GAP = 0.020            # 左右の腕どうし [m]
pytestmark = pytest.mark.skipif(not (paths.BLENDER and Path(paths.BLENDER).exists()), reason="Blender not found")


def _export(tmp, blend):
    kn5 = tmp / (blend.stem + ".kn5")
    subprocess.run([paths.BLENDER, "-b", str(blend), "--python", str(ROOT / "tools/driver_to_kn5.py"), "--", "--out", str(kn5)],
                   capture_output=True, text=True)
    assert kn5.exists()
    return kn5


@pytest.fixture(scope="module", params=["fixture", "real"])
def steer(request, tmp_path_factory):
    tmp = tmp_path_factory.mktemp("steer")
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
    seated = dp.solve_seated(rest, COCKPIT, eye_local, toe=toe)
    tracks = ds.build_steer(seated, rest, COCKPIT, LOCK, N)
    SEATED_W.clear()
    SEATED_W.update({a: dp.fk(seated) for a in "LR"})
    return rest, seated, tracks, kn5


def world_at(tracks, i):
    return dp.fk({n: ksanim.to_matrix(f[i]) for n, f in tracks.items()})


def dist_to_grip_circle(p):
    """点 p と握りの円（手のひらの中心の目標が乗る円。管の中心線から、外向きを運転手の側へ GRIP_TAU_DEG 倒した向きへ
    管の半径 + 手のひらの厚みの半分ずらした円 = dp.grip_circle）の距離。2026-11-26 改訂: 手のひらはリムの管の上。"""
    c, n, r = dp.grip_circle(COCKPIT)
    d = p - c
    off = float(np.dot(d, n))
    return float(np.hypot(np.linalg.norm(d - off * n) - r, off))


def plan_for(seated, lock):
    return ds.regrip_plan(ds.grip_arcs(seated, COCKPIT), lock, cp.GRIP_DOWN_DEG, cp.STEER_SPOKE_CLOCK_DEG)


def gripping(plan, lock, frames):
    """手 -> コマごとの「リムに載っている」（握るか滑らせる。離れている区間の両端のコマ u = 0・1 は載っている）。"""
    free = ds.free_flags(plan, lock, frames)
    return {a: [not f for f in free[a]] for a in "LR"}


def free_table(plan, lock, step=0.5):
    """離れている区間の表（手、離す角度、握り直す角度、離れている長さ）と、|θ| ≤ lock でどちらかの手が離れている角度の割合。"""
    rows = [(f.hand, f.lift_t0, f.t1, abs(f.t1 - f.lift_t0)) for f in sorted(plan, key=lambda f: (f.t0 < 0, abs(f.t0)))]
    ths = np.arange(-lock, lock + 1e-9, step)
    free = [any(0.0 < (ds.hand_state(plan, a, th)[1] or 0.0) < 1.0 for a in "LR") for th in ths]
    return rows, float(np.mean(free))


def rim_clock(W, a):
    """手のひらの中心の、ハンドルの軸まわりの角度（座った姿勢の同じ手からの時計回り、度。-180〜180）。"""
    c, ax = np.array(COCKPIT["wheel_center"]), dp.unit(np.array(COCKPIT["wheel_axis"]))

    def radial(p):
        d = p - c
        return dp.unit(d - np.dot(d, ax) * ax)
    r0 = radial(dp.palm_center(SEATED_W[a], a))
    r = radial(dp.palm_center(W, a))
    return float(np.degrees(np.arctan2(np.dot(ax, np.cross(r0, r)), np.dot(r0, r))))


SEATED_W = {}


def test_all_bones_and_frames(steer):
    _, _, tracks, _ = steer
    assert list(tracks) == [n for n, _ in BONES] and len(BONES) == 56
    assert all(len(v) == N for v in tracks.values())


def test_one_hand_always_on_rim(steer):
    """全コマで、握っている手（片方は必ず）は握りの円の上。両手が同時に離れるコマは無い。"""
    _, seated, tracks, _ = steer
    g = gripping(plan_for(seated, LOCK), LOCK, N)
    for i in range(N):
        W = world_at(tracks, i)
        assert g["L"][i] or g["R"][i], i
        for a in "LR":
            if g[a][i]:
                assert dist_to_grip_circle(dp.palm_center(W, a)) <= 0.02, (i, a)


def test_quaternion_continuity(steer):
    _, _, tracks, _ = steer
    for n, fr in tracks.items():
        for f0, f1 in zip(fr, fr[1:]):
            assert np.dot(f0.rot, f1.rot) >= 0, n


def test_elbow_bend_min(steer):
    _, _, tracks, _ = steer
    assert min(min(dp.elbow_bends(world_at(tracks, i)).values()) for i in range(N)) >= 15.0


def test_no_ik_flip(steer):
    """隣り合うコマ（1° ごと）で肘の曲げが 10° 以上・肘の位置が 0.05 m 以上跳ばない。"""
    _, _, tracks, _ = steer
    prev = None
    for i in range(N):
        W = world_at(tracks, i)
        cur = {"bend": dp.elbow_bends(W), "elbow": {a: W[dp.side_bones(a)[1]][3, :3] for a in "LR"}}
        if prev is not None:
            for a in "LR":
                assert abs(cur["bend"][a] - prev["bend"][a]) <= 10.0, (i, a)
                assert np.linalg.norm(cur["elbow"][a] - prev["elbow"][a]) <= 0.05, (i, a)
        prev = cur


def test_other_bones_static(steer):
    _, seated, tracks, _ = steer
    moving = set()
    for a in "LR":
        moving |= set(dp._desc(dp.side_bones(a)[0]))
    assert dp.side_bones("L")[0] in moving and len(moving) > 10      # 指まで含む
    for n, _ in BONES:
        if n in moving:
            continue
        ref = ksanim.from_matrix(seated[n])
        for f in tracks[n]:
            assert np.allclose(ksanim.to_matrix(f), ksanim.to_matrix(ref), atol=1e-5), n


def test_frame_direction_frame0_is_clockwise(steer):
    """コマ 0 = ハンドルを時計回り（右へ）いっぱい。両手が握っている ±GRIP_DOWN_DEG の中で、運転手の右手（_R、kn5 の −x）は
    右へ切った側（+）のほうが左へ切った側（−）より低い。"""
    _, _, tracks, _ = steer
    k = int(round(cp.GRIP_DOWN_DEG))                    # 1 コマ 1°
    Wp, W50, Wm = world_at(tracks, MID - k), world_at(tracks, MID), world_at(tracks, MID + k)
    assert dp.palm_center(W50, "R")[0] < 0                     # 中立では右手は kn5 の −x 側
    assert dp.palm_center(Wp, "R")[1] < dp.palm_center(Wm, "R")[1] - 0.05


def test_regrip_plan_rules(steer):
    """持ち替えの計画（片側 270°）:
    - 片側の持ち替えは 2〜3 回、手は交互。1 回でリムから離れているのは FREE_MIN〜FREE_MAX（30°）、速さは FREE_SPEED 以下、
      先にリムの上を滑らせて上がる区間の速さは RIM_SLIDE_SPEED 以下。握り直してから次の手が離れ始めるまで REGRIP_OVERLAP 以上。
    - |θ| ≤ lock でどちらかの手が離れている角度の割合は FREE_FRACTION_MAX（25%）以下（表を表示する）。
    - どの角度でも片手はリムに載っている。|θ| ≤ GRIP_DOWN_DEG では両手が握り、±lock では両手がリムに載っている。
    - 握る・滑らせる手の φ は窓の中。右へ切る側と左へ切る側は左右の鏡（手を入れ替え、角度の符号を変えると 1° 以内で同じ）。"""
    _, seated, _, _ = steer
    plan = plan_for(seated, LOCK)
    win = plan.windows
    rows, frac = free_table(plan, LOCK)
    print("\n手  離す(°)  握り直す(°)  離れている(°)")
    for h, t0, t1, d in rows:
        print("%s  %+8.1f  %+10.1f  %12.1f" % ({"L": "左", "R": "右"}[h], t0, t1, d))
    print("どちらかの手が離れている角度の割合 %.1f%%（|θ| ≤ %g）" % (100 * frac, LOCK))
    assert frac <= ds.FREE_FRACTION_MAX, frac
    for s_ in (1, -1):
        side = sorted((f for f in plan if f.t0 * s_ > 0), key=lambda f: abs(f.t0))
        assert 2 <= len(side) <= 3, len(side)
        assert abs(side[0].t0) >= cp.GRIP_DOWN_DEG - 1e-9
        assert abs(side[-1].t1) <= LOCK - ds.END_MARGIN + 1e-9
        for f, g in zip(side, side[1:]):
            assert f.hand != g.hand                                              # 交互
            assert abs(g.t0) - abs(f.t1) >= ds.REGRIP_OVERLAP - 1e-9
        for f in side:
            F = abs(f.t1 - f.lift_t0)
            assert ds.FREE_MIN - 1e-9 <= F <= ds.FREE_MAX + 1e-9, F
            assert abs(f.phi1 - f.lift_phi0) / F <= ds.FREE_SPEED + 1e-9
            if f.lift_t0 != f.t0:
                assert abs(f.lift_phi0 - f.phi0) / abs(f.lift_t0 - f.t0) <= ds.RIM_SLIDE_SPEED + 1e-9
            lo, hi = win[f.hand]
            for phi in (f.phi0, f.lift_phi0, f.phi1):
                assert lo - 1e-9 <= phi <= hi + 1e-9
    mirror = {(f.hand, f.t0, f.t1, f.phi0, f.phi1) for f in plan if f.t0 > 0}
    for f in (f for f in plan if f.t0 < 0):
        o = "L" if f.hand == "R" else "R"
        assert any(h == o and abs(t0 + f.t0) <= 1 and abs(t1 + f.t1) <= 1 and abs(p0 + f.phi0) <= 1 and abs(p1 + f.phi1) <= 1
                   for h, t0, t1, p0, p1 in mirror), f
    for th in np.arange(-LOCK, LOCK + 1e-9, 0.5):
        st = {a: ds.hand_state(plan, a, th, with_state=True) for a in "LR"}
        for a, (phi, u, state) in st.items():
            if state != "free":
                assert win[a][0] - 1e-6 <= phi <= win[a][1] + 1e-6, (th, a, phi)
        assert any(x[2] != "free" for x in st.values()), th                      # 片手は必ずリムに載っている
        if abs(th) <= cp.GRIP_DOWN_DEG:
            assert all(x[2] == "grip" for x in st.values()), th
        if abs(th) >= LOCK - 1e-9:
            assert all(x[2] != "free" for x in st.values()), th


@pytest.fixture(scope="module")
def production(steer, tmp_path_factory):
    """tools/driver.py が書く形（動きの範囲 = STEER_ANIM_LOCK_DEG 270°、FRAMES コマ、下がる手は GRIP_DOWN_DEG から滑らせて持ち替える）を
    ファイルに書いて読み戻したもの。"""
    import driver
    rest, seated, _, kn5 = steer
    p = tmp_path_factory.mktemp("prod") / "steer.ksanim"
    ksanim.write(ds.build_steer(seated, rest, COCKPIT, driver.STEER_ANIM_LOCK_DEG, driver.FRAMES, driver.GRIP_DOWN_DEG), p)
    SEATED_W.clear()
    SEATED_W.update({a: dp.fk(seated) for a in "LR"})
    return ksanim.read(p), rest, seated, kn5, p


def test_driver_lock_is_wheel_lock_and_frames():
    """driver3d.ini の LOCK（steer.ksanim の動きの範囲）は車のハンドルが回る片側の角度 PHYS["steer_lock_wheel"] = 270°。
    2026-11-29 の試走 susp_drift_20261129_203116 で、AC は LOCK（当時 40）を超えた角度でコマを端で止めず、2·LOCK ごとに戻すように
    再生した。下がる手が握っていられる角度（cockpit_points.GRIP_DOWN_DEG = 50°）は別の名前・別の値。コマ数は 1 コマ 1° の 541、
    コマ i の角度は θ_i = 270 − i（コマ 0 = 右いっぱい）。"""
    import driver
    assert LOCK == 270 and driver.STEER_ANIM_LOCK_DEG == 270.0 and driver.LOCK_DEG == 270.0
    assert cp.GRIP_DOWN_DEG == 50.0 and driver.GRIP_DOWN_DEG == 50.0
    assert "LOCK=270\n" in driver.driver3d_ini()
    assert driver.FRAMES == 541 == ds.frames_for(270)
    for i in range(driver.FRAMES):
        assert ds.frame_angle(i, driver.STEER_ANIM_LOCK_DEG, driver.FRAMES) == pytest.approx(ds.FRAME0_SIGN * (270 - i))
    assert ds.frame_angle(220, 270, 541) == pytest.approx(50) and ds.frame_angle(320, 270, 541) == pytest.approx(-50)


def test_production_frames_and_size(production):
    """書いた steer.ksanim は 56 本 × 541 コマ。大きさは 1.3 MB 以下（56 × 541 × 40 B ≈ 1.21 MB + 骨名）。"""
    tracks, _, _, _, path = production
    assert list(tracks) == [n for n, _ in BONES] and all(len(v) == 541 for v in tracks.values())
    size = Path(path).stat().st_size
    print("steer.ksanim %d B" % size)
    assert size <= 1_300_000


def _same_pose(f0, f1, atol=1e-5):
    return np.allclose(ksanim.to_matrix(f0), ksanim.to_matrix(f1), atol=atol)


def test_production_neutral_is_seated(production):
    """中立（コマ 270、0°）は全 56 本の骨で座った姿勢（driver_base_pos.knh と同じ。持ち替えを入れる前と同じ 9 時・3 時の握り）。"""
    tracks, _, seated, _, _ = production
    for n, fr in tracks.items():
        assert _same_pose(fr[270], ksanim.from_matrix(seated[n]), atol=2e-5), n


def test_production_inside_grip_down_same_as_before(production):
    """±GRIP_DOWN_DEG（50°）の内側（コマ 220〜320）は、両手ともハンドルと一緒に回る今までの解き方（握り点を θ 回して解く）と同じ姿勢。"""
    tracks, rest, seated, _, _ = production
    c, axis, W0, arms = ds._ctx(seated, COCKPIT)
    for i in range(220, 321):
        th = ds.frame_angle(i, 270, 541)
        B = {n: M.copy() for n, M in W0.items()}
        for a, spec in arms.items():
            ds._solve_hand(c, axis, W0, spec, th, B)
        W = world_at(tracks, i)
        for a in "LR":
            for b in dp._desc(dp.side_bones(a)[0]):
                assert np.allclose(np.asarray(W[b]).T, B[b], atol=2e-5), (i, b)


def test_production_regrip(production):
    """tools/driver.py が書く形で:
    - 全コマで片手はリムに載っていて（握るか滑らせる）、載っている手は握りの円の上（2 cm 以内）、手のひらの角度は計画の φ と 0.5° 以内。
    - 握っている手はハンドルと一緒に回る: 手のひらの角度 − ハンドルの角度 が、握っている区間の中で 0.5° 以内で一定。
      窓の端で滑らせている手（長い区間）は世界に対して止まる: 手のひらの角度が、その区間の中で 0.5° 以内で一定。
    - 全コマで手首の取り残し ≤ STOP_MISS（離れている手も届く所を通る）、肘の曲げ ≥ 15°。
    - 隣り合うコマで、手のひらの中心の移動 ≤ JUMP_MM、肘の位置の移動 ≤ 0.05 m。
    - 離れている手は握りの円から浮く（区間の真ん中で 30 mm 以上）。"""
    tracks, rest, seated, _, _ = production
    plan = plan_for(seated, LOCK)
    c, axis, W0, arms = ds._ctx(seated, COCKPIT)
    segs = {(a, k): [] for a in "LR" for k in ("grip", "slide")}
    last = {}
    prev = None
    jumps = []
    for i in range(541):
        th = ds.frame_angle(i, LOCK, 541)
        W = world_at(tracks, i)
        cur, states = {}, {}
        for a in "LR":
            phi, u, state = ds.hand_state(plan, a, th, with_state=True)
            states[a] = state
            lift = 0.0 if u is None else float(np.sin(np.pi * u))
            miss, bend, _ = ds._solve_hand(c, axis, W0, arms[a], phi, None, ds.lift_offset(c, axis, W0, arms[a][2], phi, lift))
            assert miss <= ds.STOP_MISS and bend >= 15.0, (i, a, miss, bend)
            p = dp.palm_center(W, a)
            if state != "free":
                assert dist_to_grip_circle(p) <= 0.02, (i, a)
                clock = rim_clock(W, a)
                assert abs((clock - phi + 180) % 360 - 180) <= 0.5, (i, a, clock, phi)
                if last.get(a) != (state, i - 1):
                    segs[(a, state)].append([])
                segs[(a, state)][-1].append((clock - th) if state == "grip" else clock)
                last[a] = (state, i)
            elif lift > 0.99:
                assert dist_to_grip_circle(p) >= 0.03, (i, a)
            cur[a] = (p, W[dp.side_bones(a)[1]][3, :3])
        assert any(x != "free" for x in states.values()), i
        if prev:
            for a in "LR":
                jumps.append(1000 * np.linalg.norm(cur[a][0] - prev[a][0]))
                assert np.linalg.norm(cur[a][0] - prev[a][0]) * 1000 <= JUMP_MM, (i, a)
                assert np.linalg.norm(cur[a][1] - prev[a][1]) <= 0.05, (i, a)
        prev = cur
    print("手のひらの移動の最大 %.2f mm/コマ" % max(jumps))
    for a in "LR":
        for seg in segs[(a, "grip")]:
            assert np.ptp(np.unwrap(np.radians(seg))) <= np.radians(0.5), (a, "grip", np.ptp(seg))
        held = [seg for seg in segs[(a, "slide")] if np.ptp(np.unwrap(np.radians(seg))) <= np.radians(0.5)]
        assert any(len(seg) > 20 for seg in held), a           # 窓の端で止まって滑らせる区間がある


def test_cli(steer, tmp_path):
    """CLI の既定は tools/driver.py と同じ: 動きの範囲 270°（541 コマ）、下がる手は GRIP_DOWN_DEG で持ち替える。計画を表示する。"""
    _, seated, _, kn5 = steer
    out = tmp_path / "steer.ksanim"
    r = subprocess.run(["python3", str(ROOT / "tools/driver_steer.py"), "--kn5", str(kn5), "--out", str(out)],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    t = ksanim.read(out)
    assert len(t) == 56 and all(len(v) == 541 for v in t.values())
    for n, fr in t.items():
        assert _same_pose(fr[270], ksanim.from_matrix(seated[n]), atol=2e-5), n
    assert "を離し" in r.stdout and "を握り直す" in r.stdout


def test_fingers_grip_or_open(production):
    """握っているコマの指は driver_grip_fingers.json の曲げ（座った姿勢と同じ）。離れているコマの指は、浮きに合わせて曲げを戻す
    （driver_steer.finger_open。区間の真ん中で FINGER_OPEN）。指の骨の平行移動は全コマで座った姿勢のまま。"""
    assert ds.finger_open(0.0) == 0.0 and ds.finger_open(1.0) == ds.FINGER_OPEN > 0
    tracks, _, seated, _, _ = production
    from scipy.spatial.transform import Rotation
    plan = plan_for(seated, LOCK)
    deltas = dp.load_grip_fingers()
    assert len(deltas) == 30
    for i in range(541):
        th = ds.frame_angle(i, LOCK, 541)
        for a in "LR":
            u = ds.hand_state(plan, a, th)[1]
            w = 0.0 if u is None else ds.finger_open(float(np.sin(np.pi * u)))
            for n in dp.finger_bones(a):
                ref = np.asarray(seated[n])
                M = ksanim.to_matrix(tracks[n][i])
                assert np.allclose(M[3, :3], ref[3, :3], atol=1e-5), (n, i)
                back = Rotation.from_rotvec(-w * Rotation.from_matrix(deltas[n]).as_rotvec()).as_matrix()
                assert np.allclose(M[:3, :3], back @ ref[:3, :3], atol=3e-5), (n, i, w)


def _skin(kn5_path, name, W):
    """kn5 の骨で動くメッシュ name の頂点を、書き出したバインド行列（骨ごとの逆行列）と骨の世界行列 W（行ベクトル規約）で動かす。
    返り値: (位置 N x 3, 頂点ごとのいちばん重い骨の名前)。"""
    import kn5io
    k = kn5io.read(str(kn5_path))
    out, dom = [], []
    for n in kn5io.walk(k.root):
        if n.cls != 3 or not n.name.startswith(name):
            continue
        V = np.frombuffer(n.vertices, "<f4").reshape(-1, 19).astype(float)
        names = [b for b, _ in n.bones]
        inv = [np.frombuffer(m, "<f4").reshape(4, 4).astype(float) for _, m in n.bones]
        P = np.c_[V[:, :3], np.ones(len(V))]
        acc = np.zeros((len(V), 3))
        for j in range(4):
            w, idx = V[:, 11 + j], V[:, 15 + j].astype(int)
            for bi in np.unique(idx[w > 0]):
                m = (idx == bi) & (w > 0)
                acc[m] += w[m, None] * (P[m] @ (inv[bi] @ np.asarray(W[names[bi]])))[:, :3]
        out.append(acc)
        dom.append(np.array(names, dtype=object)[V[:, 15].astype(int)])
    return np.vstack(out), np.concatenate(dom)


def _dist_to_tube_centerline(P):
    c, n, r = np.array(COCKPIT["wheel_center"]), dp.unit(np.array(COCKPIT["wheel_axis"])), COCKPIT["rim_radius"]
    d = P - c
    off = d @ n
    return np.hypot(np.linalg.norm(d - np.outer(off, n), axis=1) - r, off)


def _glove_check(kn5, W, hands, label):
    rt = COCKPIT["rim_tube_radius"]
    P, dom = _skin(kn5, "DRIVER:GLOVES", W)
    gap = _dist_to_tube_centerline(P) - rt
    for a in hands:
        hand = set(dp._desc(dp.side_bones(a)[2]))
        hv = np.array([d in hand for d in dom])
        assert gap[hv].min() >= -0.006, (label, a, float(gap[hv].min()))
        fingers = set(dp.finger_bones(a))
        near = int((gap[np.array([d in fingers for d in dom])] <= 0.010).sum())
        assert near >= 20, (label, a, near)


def test_gloves_grip_tube_without_sinking(steer):
    """本物のモデルの手袋（GLOVES）を書き出したバインド行列で動かし、θ = 0, +90, −90（コマ 270, 180, 360）の握っている手で:
    どの頂点も管に 6 mm より深く入らない（管の中心線からの距離 ≥ 管の半径 − 0.006）、
    指の頂点がいくつか管の表面から 10 mm 以内にある（手が管に触れて包んでいる）。"""
    _, seated, tracks, kn5 = steer
    if Path(kn5).stem != "dash_emperor_driver":
        pytest.skip("骨組みだけの模型には手袋の形が無い")
    g = gripping(plan_for(seated, LOCK), LOCK, N)
    for i in (MID, MID - 90, MID + 90):
        _glove_check(kn5, world_at(tracks, i), [a for a in "LR" if g[a][i]], i)


def test_gloves_grip_tube_at_regrip(production):
    """tools/driver.py が書く形で、持ち替えの両端（離す直前と握り直した直後のコマ）・0°・±lock で、握っている手の手袋が管に 6 mm より
    深く入らず、指の頂点が管の表面から 10 mm 以内にある。"""
    tracks, _, seated, kn5, _ = production
    if Path(kn5).stem != "dash_emperor_driver":
        pytest.skip("骨組みだけの模型には手袋の形が無い")
    plan = plan_for(seated, LOCK)
    g = gripping(plan, LOCK, 541)
    idx = {0, 270, 540}
    for f in plan:
        for t in (f.t0, f.lift_t0, f.t1):
            idx.add(int(round(LOCK - t)))
    for i in sorted(idx):
        _glove_check(kn5, world_at(tracks, i), [a for a in "LR" if g[a][i]], i)


def test_production_arm_clearance_to_body(production):
    """本物のモデルで、全コマ（離れている手も握っている手も）: 腕（上腕・前腕・手袋）と腿・膝・腹 ≥ BODY_GAP、手袋・前腕と胸 ≥ BODY_GAP、
    腕と頭（ヘルメット・バイザー・首）≥ BODY_GAP、左右の腕どうし ≥ ARMS_GAP（tools/driver_clearance.py で、腕の頂点から体の三角形までの距離）。"""
    import driver_clearance as dc
    tracks, _, seated, kn5, _ = production
    if Path(kn5).stem != "dash_emperor_driver":
        pytest.skip("骨組みだけの模型には体の形が無い")
    rows = dc.measure(tracks, dc.Skin(kn5), COCKPIT, LOCK)
    worst = {}
    for r in rows:
        for k, v in r.items():
            if isinstance(k, tuple) and v[0] < worst.get(k, (np.inf,))[0]:
                worst[k] = (v[0], r["theta"])
    print({"%s%s" % k: "%.1f mm（%+.0f°）" % (1000 * v[0], v[1]) for k, v in worst.items()})
    for a in "LR":
        assert worst[("脚・腹", a)][0] >= BODY_GAP, (a, worst[("脚・腹", a)])
        assert worst[("胴", a)][0] >= BODY_GAP, (a, worst[("胴", a)])
        assert worst[("頭", a)][0] >= BODY_GAP, (a, worst[("頭", a)])
        assert worst[("反対の腕", a)][0] >= ARMS_GAP, (a, worst[("反対の腕", a)])


def test_free_glove_tube(production):
    """本物のモデルで、離れている手の手袋（指・手のひら）は、管（リムの中心線の円 + 管の半径）に 6 mm より深く入らない
    （握っている手袋と同じ許容。離す・握るときに指を開きながら外・手前へ抜く）。浮き sin(πu) が 0.7 以上のコマでは管から 10 mm 以上離れる。"""
    import driver_clearance as dc
    tracks, _, seated, kn5, _ = production
    if Path(kn5).stem != "dash_emperor_driver":
        pytest.skip("骨組みだけの模型には手袋の形が無い")
    sk = dc.Skin(kn5)
    plan = plan_for(seated, LOCK)
    rt = COCKPIT["rim_tube_radius"]
    hand = {a: np.array([d in set(dp._desc(dp.side_bones(a)[2])) for d in sk.dom]) for a in "LR"}
    worst, worst_high = {}, {}
    for i in range(541):
        th = ds.frame_angle(i, LOCK, 541)
        us = {a: ds.hand_state(plan, a, th)[1] for a in "LR"}
        if all(u is None for u in us.values()):
            continue
        V = sk.pose(world_at(tracks, i))
        for a, u in us.items():
            if u is None:
                continue
            gap = float((_dist_to_tube_centerline(V[hand[a]]) - rt).min())
            worst[a] = min(worst.get(a, np.inf), gap)
            if np.sin(np.pi * u) >= 0.7:
                worst_high[a] = min(worst_high.get(a, np.inf), gap)
    print("離れている手袋と管: 最も深い %s、浮き 0.7 以上の最小 %s" % (
        {a: "%.1f mm" % (1000 * v) for a, v in worst.items()}, {a: "%.1f mm" % (1000 * v) for a, v in worst_high.items()}))
    for a in "LR":
        assert worst[a] >= -0.006, (a, worst[a])
        assert worst_high[a] >= 0.010, (a, worst_high[a])
