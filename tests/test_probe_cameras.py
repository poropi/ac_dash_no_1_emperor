"""EmperorProbe.lua の susp モードの寄りのカメラ（WHEEL_AT・SUSPCAM）を、ゲームを使わずに確かめる。

- WHEEL_AT（kn5 の車の座標での静止時の車輪中心）が spec.json・hardpoints.wheel_centre と同じであること。
- Lua は spec.json を読めないので、倍率（CAR_SCALE）を 1 つ持ち、WHEEL_AT・SUSPCAM・ALLCAM・VIEW・FORCE_Y は倍率 1 の値で書いて
  掛けている。CAR_SCALE が spec.json の scale と同じであることを確かめ、下の読み取りは掛けた後の値を返す。
- カメラから足まわりの点（上下アーム・ダンパー・駆動軸）への線を、タイヤ（円柱）がどれだけ遮るか。
  車体（BODY）は寄りの撮影の間 Lua が隠すので、遮る物はタイヤだけとして数える。前輪はハンドルいっぱい（±22°）でも数える。
  前輪は前から、後輪は後ろから撮る（試走 1 本目で、前から撮った後輪の手前に座った運転手が入ったため。Lua は運転手も隠す）。
  タイヤの中に入っている点（後輪の球関節など。リムの中で、円柱としては見えない）は数えない。
- 運転席の視点の段（steer_*）: ハンドル角を ctl.steer = 角度 / STEER_WHEEL_LOCK で入れるので、STEER_WHEEL_LOCK が物理のハンドルの切れ角
  （car.ini の STEER_LOCK）と同じであること。目から下を見る eyedown のカメラが cockpit_points の目とハンドル中心にあること。
"""
import math
import re
from pathlib import Path

import numpy as np
import pytest

import cockpit_points
import hardpoints
import physics
import spec

LUA = Path(__file__).resolve().parents[1] / "tools" / "ac" / "EmperorProbe" / "EmperorProbe.lua"
S = spec.load()
D = spec.derived(S)
LOCK = math.radians(22)        # 前輪の舵角（physics.steer_lock、docs/research/measurements.md）


def _lua_table(name):
    m = re.search(r"^local %s = \{(.*)\}\s*(?:--.*)?$" % name, LUA.read_text(), re.M)
    assert m, name
    return m.group(1)


def car_scale():
    m = re.search(r"^local CAR_SCALE = ([\d.]+)\s*$", LUA.read_text(), re.M)
    assert m
    return float(m.group(1))


def wheel_at():
    k = car_scale()
    return {n: tuple(float(x) * k for x in v.split(","))
            for n, v in re.findall(r"(\w+) = \{([-\d., ]+)\}", _lua_table("WHEEL_AT"))}


def suspcam():
    k = car_scale()
    return {n: float(v) * (1 if n == "fov" else k) for n, v in re.findall(r"(\w+) = (-?[\d.]+)", _lua_table("SUSPCAM"))}


def test_car_scale_is_the_spec_scale():
    """Lua の CAR_SCALE は spec.json の scale と同じ。倍率 1 の値で書いた表に Lua が掛けている（式が残っていること）。"""
    assert car_scale() == spec.scale()
    src = LUA.read_text()
    for line in ("for _, v in pairs(VIEW) do v.p = scaled(v.p); v.t = scaled(v.t) end",
                 "for k, v in pairs(WHEEL_AT) do WHEEL_AT[k] = scaled(v) end",
                 "for _, k in ipairs({'out', 'up', 'fwd', 'aimIn', 'aimUp'}) do SUSPCAM[k] = SUSPCAM[k] * CAR_SCALE end",
                 "ALLCAM.p = scaled(ALLCAM.p); ALLCAM.t = scaled(ALLCAM.t)"):
        assert line in src, line
    m = re.search(r"^local FORCE_Y = ([\d.]+) \* CAR_SCALE", src, re.M)
    assert m and float(m.group(1)) * car_scale() == pytest.approx(physics.PHYS["cg_height"])   # 力を加える高さ = 重心の高さ


def to_kn5(p):
    return np.array([-p[0], p[2], p[1]])          # Blender (x, y, z) -> kn5 (x = -bx, y = bz, z = by)


def test_wheel_at_matches_spec():
    w = wheel_at()
    assert set(w) == set(hardpoints.WHEELS)
    for k in hardpoints.WHEELS:
        assert w[k] == pytest.approx(tuple(to_kn5(hardpoints.wheel_centre(S, k))), abs=1e-3)
    assert w["LF"][0] > 0                          # kn5 +x = 車の左（c.side）


def _points(w):
    """足まわりの見たい点（kn5）: 上下アームの内側の中点から球関節までの 30・60・85 %、ダンパーの上から下の 0・30・60・90 %、駆動軸の中点。"""
    h = {k: to_kn5(v) for k, v in hardpoints.table(S)[w].items()}
    up = (h["ARM_UP_IN_F"] + h["ARM_UP_IN_R"]) / 2
    lo = (h["ARM_LO_IN_F"] + h["ARM_LO_IN_R"]) / 2
    pts = [a + (b - a) * f for a, b in ((up, h["ARM_UP_OUT"]), (lo, h["ARM_LO_OUT"])) for f in (0.3, 0.6, 0.85)]
    pts += [h["DAMPER_TOP"] + (h["DAMPER_BOT"] - h["DAMPER_TOP"]) * f for f in (0.0, 0.3, 0.6, 0.9)]
    pts.append((h["SHAFT_IN"] + h["SHAFT_OUT"]) / 2)
    return pts


def _in_tyre(q, c, r, hw, steer):
    """q がタイヤの円柱（中心 c、半径 r、幅の半分 hw、車軸は kn5 の x、steer だけ上下の軸まわりに回る）の中か。"""
    d = q - c
    ca, sa = math.cos(steer), math.sin(steer)
    x = ca * d[0] - sa * d[2]
    z = sa * d[0] + ca * d[2]
    return abs(x) <= hw and d[1] ** 2 + z ** 2 <= r * r


BODY_HALF_W = 0.13            # blender/m1_box_buggy.py の箱（幅 0.26、2026-11-29 に 0.90 から細くした）。箱のスクリプトの直書きのまま（倍率を掛けていない）
BODY_Y = (S["ground_clearance"], S["ground_clearance"] + 0.60)   # 高さ 0.60 も同じ
BODY_HALF_L = S["length"] / 2


def _in_body(q):
    return abs(q[0]) <= BODY_HALF_W and BODY_Y[0] <= q[1] <= BODY_Y[1] and abs(q[2]) <= BODY_HALF_L


def visible(w, steer=0.0, body=False):
    """(見える点の数, 数えた点の数)。カメラは Lua の suspCamPose と同じ式。body=True なら、Lua が車体を隠せなかったときの見え方
    （箱も遮る物として数える）。"""
    c = np.array(wheel_at()[w])
    cam = suspcam()
    s = 1.0 if c[0] > 0 else -1.0
    f = 1.0 if c[2] > 0 else -1.0                 # 前輪は前、後輪は後ろ（Lua の suspCamPose と同じ）
    pos = c + np.array([s * cam["out"], cam["up"], f * cam["fwd"]])
    r = D["r_f"] if w[1] == "F" else D["r_r"]
    hw = S["tyre_width_" + ("f" if w[1] == "F" else "r")] / 2
    seen = n = 0
    for p in _points(w):
        if _in_tyre(p, c, r, hw, steer):
            continue
        n += 1
        seen += not any(_in_tyre(q, c, r, hw, steer) or (body and _in_body(q))
                        for q in (pos + (p - pos) * t for t in np.linspace(0, 0.98, 300)))
    return seen, n


def test_camera_outside_the_tyre_and_ahead():
    cam = suspcam()
    assert cam["fwd"] > max(D["r_f"], D["r_r"]) + 0.3 * car_scale()     # タイヤの前（後輪は後ろ）のふちより十分外
    assert cam["out"] >= 0 and cam["fov"] > 0


def test_rear_close_ups_are_behind_the_rear_wheels():
    """後輪の寄りは後輪の後ろ 1.4 m・上 0.8 m・外 0.1 m（倍率 1。前輪の置き方の前後の鏡写し）。Lua の式（f = w[3] > 0 and 1 or -1）を確かめる。"""
    src = LUA.read_text()
    assert "local f = w[3] > 0 and 1 or -1" in src and "w[3] + f * SUSPCAM.fwd" in src
    cam = suspcam()
    for w in ("LR", "RR"):
        c = np.array(wheel_at()[w])
        assert c[2] < 0
        pos = c + np.array([(1 if c[0] > 0 else -1) * cam["out"], cam["up"], -cam["fwd"]])
        k = car_scale()
        assert pos[2] == pytest.approx(c[2] - 1.40 * k) and pos[1] == pytest.approx(c[1] + 0.80 * k)
        assert abs(pos[0]) == pytest.approx(abs(c[0]) + 0.10 * k)
        assert pos[2] < -S["length"] / 2                    # 車体の後ろの端より後ろ（運転手・車体は前に来る）


@pytest.mark.parametrize("w", hardpoints.WHEELS)
def test_close_up_sees_the_suspension_at_rest(w):
    """静止で見える点: 前輪 10/11、後輪 8/11。後輪は後ろから撮るので、前寄りにある下アームの 60 % の点
    （下アームの前の取付は車輪中心より 0.30 m 前、後ろの取付は 0.15 m 後ろ）もタイヤに隠れる（前から撮ったときは 9/11）。"""
    seen, n = visible(w)
    assert n >= 9 and seen >= (9 if w[1] == "F" else 8), (seen, n)


@pytest.mark.parametrize("w", ["LF", "RF"])
def test_close_up_still_sees_most_at_full_lock(w):
    for steer in (LOCK, -LOCK):
        seen, n = visible(w, steer)
        assert seen / n >= 0.6, (steer, seen, n)


def test_a_side_view_would_hide_the_arms():
    """寄りのカメラを真横（out 1.4、fwd 0.3。倍率 1）にすると、タイヤが腕を隠す（前寄りにした理由）。"""
    c = np.array(wheel_at()["LF"])
    pos = c + np.array([1.4, 0.5, 0.3]) * car_scale()
    pts = [p for p in _points("LF") if not _in_tyre(p, c, D["r_f"], S["tyre_width_f"] / 2, 0)]
    seen = sum(not any(_in_tyre(pos + (p - pos) * t, c, D["r_f"], S["tyre_width_f"] / 2, 0)
                       for t in np.linspace(0, 0.98, 300)) for p in pts)
    assert seen / len(pts) < 0.5


@pytest.mark.parametrize("w", hardpoints.WHEELS)
def test_narrow_body_does_not_hide_the_suspension(w):
    """箱を幅 0.26 にしたので、Lua が車体を隠せなくても見える点の数は変わらない（幅 0.90 のときは内側の腕・ダンパーを覆っていた）。"""
    assert visible(w, body=True) == visible(w)
    if w[1] == "F":
        for steer in (LOCK, -LOCK):
            assert visible(w, steer, body=True) == visible(w, steer)


def test_steer_states_use_the_cars_wheel_lock():
    m = re.search(r"^local STEER_WHEEL_LOCK = (\d+)\s*$", LUA.read_text(), re.M)
    assert m and int(m.group(1)) == physics.PHYS["steer_lock_wheel"] == 270
    shots = dict(re.findall(r"(steer_[pm]\d{3}) = (-?\d+)", _lua_table("STEER_SHOT")))
    assert shots == {"steer_p000": "0", "steer_p020": "20", "steer_p040": "40", "steer_p090": "90", "steer_p270": "270",
                     "steer_m270": "-270"}
    for name, deg in shots.items():           # 名前の p/m と 3 桁が角度と合う
        assert (name[6] == "m") == (int(deg) < 0) and int(name[7:]) == abs(int(deg))


def test_eyedown_camera_is_at_the_drivers_eye_looking_at_the_hub():
    t = _lua_table("EYEDOWN")
    p, tg = (tuple(float(x) for x in v.split(",")) for v in re.findall(r"[pt] = \{([-\d., ]+)\}", t))
    assert np.allclose(p, cockpit_points.DRIVER_EYE, atol=1e-6) and np.allclose(tg, cockpit_points.STEER_HUB, atol=1e-6)
    # 両手（リムの 9 時・3 時、管の外側まで）が縦横とも 60° の画角の中に入る
    d = np.subtract(tg, p)
    dist = float(np.linalg.norm(d))
    half = math.degrees(math.atan((cockpit_points.RIM_RADIUS + cockpit_points.RIM_TUBE_RADIUS + 0.05) / dist))
    assert half < 30 and float(re.search(r"fov = (\d+)", t).group(1)) == 60
