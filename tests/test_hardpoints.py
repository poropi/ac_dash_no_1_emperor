import math

import numpy as np
import pytest

import hardpoints
import spec

WHEELS = ("LF", "RF", "LR", "RR")
# 車全体の倍率（spec.json の scale、2026-11-29 ユーザー決定 1.30）。このファイルの長さの数字は倍率 1（全長 2.80 m）の値で書き、K を掛ける。
# 角度・比（てこ比・ストローク ÷ 長さ）は倍率で変わらないので掛けない。
K = spec.scale()
KEYS = {"ARM_UP_IN_F", "ARM_UP_IN_R", "ARM_UP_OUT", "ARM_LO_IN_F", "ARM_LO_IN_R", "ARM_LO_OUT",
        "DAMPER_TOP", "DAMPER_BOT", "SHAFT_IN", "SHAFT_OUT", "TIEROD_IN", "TIEROD_OUT"}
AC_NAMES = {"ARM_UP_IN_F": "WBCAR_TOP_FRONT", "ARM_UP_IN_R": "WBCAR_TOP_REAR",
            "ARM_LO_IN_F": "WBCAR_BOTTOM_FRONT", "ARM_LO_IN_R": "WBCAR_BOTTOM_REAR",
            "ARM_UP_OUT": "WBTYRE_TOP", "ARM_LO_OUT": "WBTYRE_BOTTOM",
            "TIEROD_IN": "WBCAR_STEER", "TIEROD_OUT": "WBTYRE_STEER"}


@pytest.fixture(scope="module")
def s():
    return spec.load()


@pytest.fixture(scope="module")
def t(s):
    return hardpoints.table(s)


def P(t, w, k):
    return np.array(t[w][k], float)


def axle(w):
    return "f" if w[1] == "F" else "r"


def travel_ends(s, w):
    """(バンプ量, リバウンド量) — 車輪中心の上下。ストロークを spec の比で上下に分ける。"""
    tr = s["travel_" + axle(w)]
    bump = tr * s["travel_bump_share"]
    return bump, -(tr - bump)


def rotate(p, a, b, ang):
    """点 p を、a→b を軸に ang [rad] 回す（Rodrigues）。"""
    u = (b - a) / np.linalg.norm(b - a)
    v = p - a
    return a + v * math.cos(ang) + np.cross(u, v) * math.sin(ang) + u * np.dot(u, v) * (1 - math.cos(ang))


def arm_angle_for(t, w, arm, dz):
    """球関節が dz だけ上がる、アームのヒンジ軸まわりの回転角（符号込み）。"""
    a, b, out = P(t, w, arm + "_IN_F"), P(t, w, arm + "_IN_R"), P(t, w, arm + "_OUT")
    hz = (a[2] + b[2]) / 2
    L = abs(out[0] - a[0])
    ang = math.asin((out[2] - hz + dz) / L) - math.asin((out[2] - hz) / L)
    for sign in (1, -1):
        if abs(rotate(out, a, b, sign * ang)[2] - out[2] - dz) < 1e-9:
            return sign * ang
    raise AssertionError("回転の向きが決まらない")


def moved(t, w, dz):
    """車輪を dz 動かしたときの点（上下アームが回り、車輪側の点は平行移動する。等長平行アーム）。"""
    q = {k: P(t, w, k) for k in KEYS}
    for arm in ("ARM_UP", "ARM_LO"):
        ang = arm_angle_for(t, w, arm, dz)
        a, b = P(t, w, arm + "_IN_F"), P(t, w, arm + "_IN_R")
        q[arm + "_OUT"] = rotate(P(t, w, arm + "_OUT"), a, b, ang)
        if arm == "ARM_LO":
            q["DAMPER_BOT"] = rotate(P(t, w, "DAMPER_BOT"), a, b, ang)
    # アップライトは等長平行アームなので平行移動。車輪側の点はアームの外側の点と同じだけ動く
    d = q["ARM_LO_OUT"] - P(t, w, "ARM_LO_OUT")
    for k in ("SHAFT_OUT", "TIEROD_OUT"):
        q[k] = P(t, w, k) + d
    return q


def seg_dist(p1, q1, p2, q2, n=401):
    u = np.linspace(0, 1, n)
    A = p1 + np.outer(u, q1 - p1)
    B = p2 + np.outer(u, q2 - p2)
    return np.min(np.linalg.norm(A[:, None, :] - B[None, :, :], axis=2))


def test_keys(t):
    assert set(t) == set(WHEELS)
    for w in WHEELS:
        assert set(t[w]) == KEYS, w
        for k, v in t[w].items():
            assert len(v) == 3 and all(isinstance(c, float) for c in v), (w, k)


def test_left_right_mirror(t):
    for l, r in (("LF", "RF"), ("LR", "RR")):
        for k in KEYS:
            x, y, z = t[l][k]
            assert t[r][k] == pytest.approx((-x, y, z), abs=1e-12), (l, k)
            assert x < 0, (l, k)                      # 車の左は Blender の −X


def test_front_rear_placement(s, t):
    d = spec.derived(s)
    for w in WHEELS:
        ay = d["axle_y_" + axle(w)]
        assert t[w]["ARM_UP_IN_F"][1] == pytest.approx(ay + 0.15 * K)
        assert t[w]["ARM_UP_IN_R"][1] == pytest.approx(ay - 0.15 * K)
        # 下アームは前の脚を前へ出した非対称（ダンパーの下の受けを車軸より前に置くため）
        assert t[w]["ARM_LO_IN_F"][1] == pytest.approx(ay + 0.30 * K)
        assert t[w]["ARM_LO_IN_R"][1] == pytest.approx(ay - 0.15 * K)
        assert t[w]["ARM_LO_OUT"][1] == pytest.approx(ay)
        assert t[w]["SHAFT_OUT"][2] == pytest.approx(d["wheel_z_" + axle(w)])


def test_arms_level_at_rest(t):
    for w in WHEELS:
        for arm in ("ARM_UP", "ARM_LO"):
            zs = [t[w][arm + k][2] for k in ("_IN_F", "_IN_R", "_OUT")]
            assert max(zs) - min(zs) <= 0.02 * K, (w, arm)


def test_ball_joints_inside_wheel(s, t):
    for w in WHEELS:
        half = s["track_" + axle(w)] / 2
        for k in ("ARM_UP_OUT", "ARM_LO_OUT"):
            assert abs(t[w][k][0]) <= half - 0.05 * K, (w, k)
        for k in ("ARM_UP_IN_F", "ARM_UP_IN_R", "ARM_LO_IN_F", "ARM_LO_IN_R"):
            assert abs(t[w][k][0]) >= 0.18 * K, (w, k)


def test_no_inversion_over_travel(s, t):
    for w in WHEELS:
        a, b, out = P(t, w, "ARM_LO_IN_F"), P(t, w, "ARM_LO_IN_R"), P(t, w, "ARM_LO_OUT")
        for dz in travel_ends(s, w):
            q = moved(t, w, dz)["ARM_LO_OUT"]
            assert q[2] - out[2] == pytest.approx(dz, abs=1e-9)
            hz = (a[2] + b[2]) / 2
            ang = math.degrees(math.atan2(q[2] - hz, abs(q[0] - a[0])))
            assert abs(ang) <= 40.0, (w, dz, ang)
            assert abs(q[0]) > abs(a[0]), (w, dz)       # 球関節がピボットより内側へ回り込まない


def test_damper_stroke_covers_travel(s, t):
    for w in WHEELS:
        top = P(t, w, "DAMPER_TOP")
        rest = np.linalg.norm(top - P(t, w, "DAMPER_BOT"))
        bump, droop = travel_ends(s, w)
        lb = np.linalg.norm(top - moved(t, w, bump)["DAMPER_BOT"])
        ld = np.linalg.norm(top - moved(t, w, droop)["DAMPER_BOT"])
        assert lb < rest < ld, w                      # 上がると縮み、下がると伸びる
        assert ld - lb <= 0.45 * rest, (w, ld - lb, rest)


def test_parts_clear_each_other(s, t):
    """軸線どうしの最短距離（静止・上下端）を 0.035 × K 以上にする（倍率 1 で管の半径 0.0125＋ダンパーの下側 0.02 ほど）。
    ダンパー対 駆動軸・上アームの脚・タイロッド、駆動軸とタイロッド対 上下アームの脚、駆動軸対 タイロッド。"""
    for w in WHEELS:
        bump, droop = travel_ends(s, w)
        for dz in (0.0, bump, droop):
            q = moved(t, w, dz)
            damper = (q["DAMPER_BOT"], q["DAMPER_TOP"])
            others = {
                "shaft": (q["SHAFT_IN"], q["SHAFT_OUT"]),
                "arm_up_front_leg": (q["ARM_UP_IN_F"], q["ARM_UP_OUT"]),
                "arm_up_rear_leg": (q["ARM_UP_IN_R"], q["ARM_UP_OUT"]),
                "tierod": (q["TIEROD_IN"], q["TIEROD_OUT"]),
            }
            for name, seg in others.items():
                assert seg_dist(*damper, *seg) >= 0.035 * K, (w, dz, name)
            # 駆動軸とタイロッドはアームと当たらない
            for a_name in ("shaft", "tierod"):
                for leg in ("ARM_UP_IN_F", "ARM_UP_IN_R", "ARM_LO_IN_F", "ARM_LO_IN_R"):
                    out = q["ARM_UP_OUT"] if leg.startswith("ARM_UP") else q["ARM_LO_OUT"]
                    assert seg_dist(*others[a_name], q[leg], out) >= 0.035 * K, (w, dz, a_name, leg)
            assert seg_dist(*others["shaft"], *others["tierod"]) >= 0.035 * K, (w, dz)


def test_tierod_follows_upright(s, t):
    """等長平行アームなので、タイロッドもアームと平行・同じ長さにすると上下でトーが変わらない。"""
    for w in WHEELS:
        lo = abs(t[w]["ARM_LO_OUT"][0] - t[w]["ARM_LO_IN_F"][0])
        tie = abs(t[w]["TIEROD_OUT"][0] - t[w]["TIEROD_IN"][0])
        assert tie == pytest.approx(lo, abs=1e-9)
        assert t[w]["TIEROD_OUT"][2] == pytest.approx(t[w]["TIEROD_IN"][2])
        assert t[w]["TIEROD_OUT"][1] == pytest.approx(t[w]["TIEROD_IN"][1])
        for dz in travel_ends(s, w):
            q = moved(t, w, dz)
            rod = np.linalg.norm(q["TIEROD_OUT"] - P(t, w, "TIEROD_IN"))
            assert rod == pytest.approx(tie, abs=1e-6), (w, dz)


def test_wheel_centre(s):
    d = spec.derived(s)
    assert hardpoints.wheel_centre(s, "LF") == pytest.approx((-s["track_f"] / 2, d["axle_y_f"], d["wheel_z_f"]))
    assert hardpoints.wheel_centre(s, "RR") == pytest.approx((s["track_r"] / 2, d["axle_y_r"], d["wheel_z_r"]))


def test_to_ac_inward_positive(s, t):
    for w in WHEELS:
        ac = hardpoints.to_ac(t, w)
        assert set(ac) == set(AC_NAMES.values()), w
        assert hardpoints.to_ac(t, w, s) == ac
        cx, cy, cz = hardpoints.wheel_centre(s, w)
        for k, name in AC_NAMES.items():
            x, y, z = ac[name]
            bx, by, bz = t[w][k]
            assert x == pytest.approx(abs(cx) - abs(bx)), (w, name)   # 内向き正
            assert y == pytest.approx(bz - cz), (w, name)              # 車輪中心からの上
            assert z == pytest.approx(by - cy), (w, name)              # 前が正
        for name in ("WBCAR_TOP_FRONT", "WBCAR_TOP_REAR", "WBCAR_BOTTOM_FRONT", "WBCAR_BOTTOM_REAR", "WBCAR_STEER"):
            assert ac[name][0] > 0, (w, name)
        assert ac["WBCAR_TOP_FRONT"][1] == pytest.approx(0.12 * K)
        assert ac["WBCAR_BOTTOM_FRONT"][1] == pytest.approx(-0.10 * K)
        assert ac["WBCAR_TOP_FRONT"][2] == pytest.approx(0.15 * K)
        assert ac["WBCAR_TOP_REAR"][2] == pytest.approx(-0.15 * K)
        assert ac["WBCAR_STEER"][2] == pytest.approx(-0.12 * K)
    # 左右で同じ値（AC は 1 軸ぶんを左右に使う）
    for l, r in (("LF", "RF"), ("LR", "RR")):
        al, ar = hardpoints.to_ac(t, l), hardpoints.to_ac(t, r)
        for name in AC_NAMES.values():
            assert al[name] == pytest.approx(ar[name], abs=1e-12), (l, name)


def point_seg_dist(p, a, b):
    u = np.clip(np.dot(p - a, b - a) / np.dot(b - a, b - a), 0, 1)
    return np.linalg.norm(p - (a + u * (b - a)))


def test_damper_mount_ahead_of_axle(s, t):
    """画像（side_left.png）では前のダンパーが車軸より前にある。上下の取付とも車軸の 0.08 × K 以上前。
    後ろは rear.png で車軸より後ろに見える（下の目玉が駆動軸の手前に写る）が、後ろへ置くと下の取付が下アームの後ろの脚の上になり、
    トーリンク（車軸の −0.12）と 0.06 離せない（最大 0.041、2026-11-29 M2）。後ろも前に置く（hardpoints の docstring）。"""
    d = spec.derived(s)
    for w in WHEELS:
        ay = d["axle_y_" + axle(w)]
        for k in ("DAMPER_TOP", "DAMPER_BOT"):
            assert t[w][k][1] - ay >= 0.08 * K - 1e-9, (w, k)


def test_damper_bottom_on_lower_arm(t):
    """ダンパーの下は、下アームの前の脚から 0.03 × K 以内（脚に付く張り出し）、下アームと同じ高さ。"""
    for w in WHEELS:
        bot = P(t, w, "DAMPER_BOT")
        assert point_seg_dist(bot, P(t, w, "ARM_LO_IN_F"), P(t, w, "ARM_LO_OUT")) <= 0.03 * K + 1e-9, w
        assert bot[2] == pytest.approx(t[w]["ARM_LO_OUT"][2])


def test_damper_clearance(s, t):
    """ダンパーの軸と、駆動軸・上アームの 2 本の脚・下アームの後ろの脚・タイロッドの軸の最短距離が
    静止・バンプ端・リバウンド端のすべてで 0.06 × K 以上（下アームの前の脚はダンパーが乗るので除く）。"""
    for w in WHEELS:
        bump, droop = travel_ends(s, w)
        for dz in (0.0, bump, droop):
            q = moved(t, w, dz)
            damper = (q["DAMPER_TOP"], q["DAMPER_BOT"])
            others = {
                "shaft": (q["SHAFT_IN"], q["SHAFT_OUT"]),
                "arm_up_front_leg": (q["ARM_UP_IN_F"], q["ARM_UP_OUT"]),
                "arm_up_rear_leg": (q["ARM_UP_IN_R"], q["ARM_UP_OUT"]),
                "arm_lo_rear_leg": (q["ARM_LO_IN_R"], q["ARM_LO_OUT"]),
                "tierod": (q["TIEROD_IN"], q["TIEROD_OUT"]),
            }
            for name, seg in others.items():
                dist = seg_dist(*damper, *seg)
                assert dist >= 0.06 * K, (w, dz, name, round(dist, 4))


def test_export_json_roundtrips_table(tmp_path, s, t):
    import json
    hardpoints.export(s, tmp_path)
    doc = json.load(open(tmp_path / "hardpoints.json"))
    assert (tmp_path / "hardpoints.png").stat().st_size > 10000
    assert {w: {k: tuple(v) for k, v in e["points"].items()} for w, e in doc["wheels"].items()} == t
    for w in WHEELS:
        assert tuple(doc["wheels"][w]["wheel_centre"]) == hardpoints.wheel_centre(s, w)
    assert doc["tyre_radius"] == pytest.approx({"f": 0.315 * K, "r": 0.355 * K}, abs=1e-12)
    assert doc["spring"]["outer_r"] == hardpoints.SPRING_OUTER_R


def test_damper_matches_concept_images(s, t):
    """2026-11-29 M2: ダンパーは完成イメージに合わせて低く短く（docs/research/measurements.md の「2026-11-29 M2」）。
    画像から測った取付（front.png・rear.png の左右の間の半分、車輪中心からの高さ）と、遠近と読み取りの誤差 ±0.03 で合う。
    測った値は倍率 1（全長 2.80 m）の車に当てた値なので、拡大後は値も誤差も K 倍で比べる（形は同じ）。
    上の端はタイヤの上の端より低い（M1 の表ではヘッドライトの高さまで来て、ノーズの「496」の両脇に立った）。"""
    measured = {"f": {"top_x": 0.265, "top_dz": (0.203, 0.259), "bot_x": 0.333},
                "r": {"top_x": 0.265, "top_dz": (0.212, 0.218), "bot_x": 0.347}}
    d = spec.derived(s)
    for w in WHEELS:
        a = axle(w); m = measured[a]
        top, bot = t[w]["DAMPER_TOP"], t[w]["DAMPER_BOT"]
        dz = top[2] - d["wheel_z_" + a]
        assert abs(abs(top[0]) - m["top_x"] * K) <= 0.03 * K, (w, top)
        assert (m["top_dz"][0] - 0.03) * K <= dz <= (m["top_dz"][1] + 0.03) * K, (w, dz)
        assert abs(abs(bot[0]) - m["bot_x"] * K) <= 0.03 * K, (w, bot)
        assert top[2] < d["wheel_z_" + a] + d["r_" + a], w          # タイヤの上の端より低い
        assert max(hardpoints.damper_lengths(s, w)) <= 0.40 * K, w  # 伸び端でも 0.40 m（倍率 1）以下（M1 は 0.63〜0.69）


def test_spring_seat_lengths(s):
    """外装 01b（astra の report.md「依頼 01b」2）: 上アイ → 上のばね受け 0.072、下のばね受け → 下アイ 0.032（4 輪同じ）。
    受けの間 = アイ間 − 0.104。静止は 前 0.223283・後 0.219804（外装の報告の値。こちらのアイ間の計算と突き合わせる）。
    どれも倍率 1 の外装の値で、拡大後は K 倍。"""
    assert (hardpoints.SPRING_SEAT_TOP, hardpoints.SPRING_SEAT_BOT) == pytest.approx((0.072 * K, 0.032 * K), abs=1e-12)
    for w in WHEELS:
        eye = hardpoints.damper_lengths(s, w)
        seat = hardpoints.spring_lengths(s, w)
        assert seat == pytest.approx(tuple(L - 0.104 * K for L in eye), abs=1e-12)
        assert seat[0] < seat[1] < seat[2] and seat[0] > 0.15 * K, w
        assert seat[1] == pytest.approx({"F": 0.223283, "R": 0.219804}[w[1]] * K, abs=1e-5), w
