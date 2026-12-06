"""EmperorProbe.lua の susp モードを作り物の API で回す（tests/probe_sim.py）。lupa が無ければ飛ばす。

lupa はこの Mac の python3 には入れていない。回し方は tests/probe_sim.py の先頭に書いた（使い捨ての venv）。
3 本目からの順序: 止まったまま still → bump（押し下げ）→ droop（引き上げ）→ roll_left → roll_right → lock_left → lock_right。
その後にハンドル角の段 steer_p000・p020・p040・p090・p270・m270（運転席の視点で cockpit と eyedown の 2 枚ずつ、susp の csv の行は無し）。
力は physics.addForce。1 回の呼び出しがどれだけ効くかは資料に無いので、作り物では gain（1 / 0.18 / 0.08）を替えて試す。
"""
import re

import pytest

pytest.importorskip("lupa")
import probe_sim  # noqa: E402
import summarize  # noqa: E402

CAMS = ["LF", "RF", "LR", "RR", "all"]
STATES = ["still", "bump", "droop", "roll_left", "roll_right", "lock_left", "lock_right"]
FORCE_STATES = ("bump", "droop", "roll_left", "roll_right")
ALL35 = ["susp_%s_%s" % (st, c) for st in STATES for c in CAMS]
NOFORCE15 = [s for s in ALL35 if s.split("_")[1] in ("still", "lock")]
STEER_DEG = [0, 20, 40, 90, 270, -270]
STEER_STATES = ["steer_%s%03d" % ("m" if d < 0 else "p", abs(d)) for d in STEER_DEG]
STEER12 = ["%s_%s" % (st, c) for st in STEER_STATES for c in ("cockpit", "eyedown")]
ALL47 = ALL35 + STEER12
NOFORCE27 = NOFORCE15 + STEER12
LO, HI = 0.08, 0.13          # 静止からの差の帯（Lua の TARGET_LO・TARGET_HI）
SETTLE_S = 1.5               # 打ち切りの後、力を加えない間（Lua の SETTLE_S）


def rows(r):
    return [l for l in r["susp_csv"].splitlines()[1:] if l]


def saved(r):
    return [l for l in r["log"].splitlines() if l.startswith("saved susp_")]


def aborts(r):
    """打ち切りの行の (状態, 理由, 時刻)。"""
    return [(m.group(1), m.group(2), float(m.group(3)))
            for m in re.finditer(r"^susp [\d.]+ abort (\w+) (.*?) t=([\d.]+) ", r["log"], re.M)]


def state_of(shot):
    return (shot[len("susp_"):] if shot.startswith("susp_") else shot).rsplit("_", 1)[0]


def check_band(r):
    """撮った瞬間の作り物の 4 輪の静止からの差（d）が、状態ごとの帯に入っていること。"""
    for name, d in zip(r["shots"], r["d"]):
        st = state_of(name)
        if st == "bump":
            assert all(LO <= x <= HI for x in d), (name, d)
        elif st == "droop":
            assert all(-HI <= x <= -LO for x in d), (name, d)
        elif st in ("roll_left", "roll_right"):
            s = 1 if st == "roll_left" else -1
            assert LO <= s * (d[0] - d[1]) <= HI and LO <= s * (d[2] - d[3]) <= HI, (name, d)
        else:
            assert all(abs(x) < 0.005 for x in d), (name, d)


def no_force_after_aborts(r):
    """打ち切りの後、次の状態に入るまで（SETTLE_S）physics.addForce を呼んでいないこと。"""
    for st, why, t in aborts(r):
        assert not [x for x in r["force_times"] if t < x < t + SETTLE_S - 0.05], (st, why, t)


def test_susp_takes_47_photos_and_140_rows(tmp_path):
    r = probe_sim.run(tmp_path / "o", duration=180)
    assert r["complete"] and r["shots"] == ALL47 and len(rows(r)) == 140    # ハンドル角の段は susp の csv に行を足さない
    assert "ctlerr" not in r["log"] and "all done" in r["log"] and "abort" not in r["log"] and "skip" not in r["log"]
    hidden = [i["body_hidden"] for i in r["shot_info"]]
    assert hidden == [c != "all" for st in STATES for c in CAMS] + [False] * 12
    assert [i["driver_hidden"] for i in r["shot_info"]] == hidden            # 寄りでは運転手も隠す
    assert all(i["kmh"] < 0.01 and i["brake"] == 1 for i in r["shot_info"])   # 止まったまま、ブレーキ 1
    assert r["max_dist"] < 0.01 and r["min_gear"] == 0                        # 動かない、ギアはニュートラルのまま
    assert r["force_calls"] > 0 and r["force_calls_after_finish"] == 0 and r["awake"] > 0
    assert "rest travel LF=0.1935 RF=0.1935 LR=0.1486 RR=0.1486 (mean of 5 photos)" in r["log"]
    check_band(r)


@pytest.mark.parametrize("opts", [{"gain": 1.0}, {"gain": 0.18}, {"gain": 0.08}, {"gain": 0.18, "hitch": True},
                                  {"gain": 1.0, "hitch": True}])
def test_force_states_reach_the_band(tmp_path, opts):
    """1 回の addForce の効きが 1・0.18（60 fps で 333 Hz の 1 ステップ）・0.08（約 27 fps）でも、撮影で長いフレーム（0.25 秒）が
    挟まっても、倍率を測った travel から合わせて帯に入れて撮る。時間は 180 秒の上限に余裕を残す。"""
    r = probe_sim.run(tmp_path / "o", duration=180, **opts)
    assert r["complete"] and r["shots"] == ALL47 and "abort" not in r["log"] and "all done" in r["log"]
    assert r["sim_s"] < 110      # ハンドル角の段（12 枚）を足して約 17 秒延びた。最も遅い gain 0.18・hitch で 98.2 秒（2026-11-29）
    check_band(r)
    assert all(" reached=true " in l for l in saved(r) if state_of(l.split()[1]) in FORCE_STATES)


def test_rows_have_force_steer_and_displacement(tmp_path):
    """susp-<tag>.csv は t,state,wheel,susp_travel,kmh の後ろに d_travel,force_n,front_steer_deg,disp_m,roll_deg,pitch_deg。
    力は押し下げで +、引き上げで −、ロールは下げる側が +。舵角は lock_left で +23（左）、lock_right で −23。"""
    r = probe_sim.run(tmp_path / "o", duration=180)
    assert r["susp_csv"].splitlines()[0] == ("t,state,wheel,susp_travel,kmh,d_travel,force_n,front_steer_deg,disp_m,roll_deg,"
                                             "pitch_deg")
    p = tmp_path / "susp-T.csv"
    p.write_text(r["susp_csv"])
    by = {}
    for x in summarize.susp_rows(p):
        by.setdefault(x["state"], []).append(x)
    assert set(by) == set(STATES) and all(len(v) == 20 for v in by.values())
    f = lambda st, w: [x["force_n"] for x in by[st] if x["wheel"] == w]
    assert all(v > 0 for w in ("LF", "RF", "LR", "RR") for v in f("bump", w))
    assert all(v < 0 for w in ("LF", "RF", "LR", "RR") for v in f("droop", w))
    assert all(v > 0 for v in f("roll_left", "LF") + f("roll_left", "LR") + f("roll_right", "RF") + f("roll_right", "RR"))
    assert all(v < 0 for v in f("roll_left", "RF") + f("roll_left", "RR") + f("roll_right", "LF") + f("roll_right", "LR"))
    assert all(x["force_n"] == 0 for st in ("still", "lock_left", "lock_right") for x in by[st])
    assert all(x["front_steer_deg"] > 20 for x in by["lock_left"]) and all(x["front_steer_deg"] < -20 for x in by["lock_right"])
    assert all(abs(x["front_steer_deg"]) < 1 for st in STATES[:5] for x in by[st])
    assert all(x["disp_m"] < 0.01 for v in by.values() for x in v)
    assert all(LO <= x["d_travel"] <= HI for x in by["bump"])
    # saved の行: 4 輪の travel・力・舵角・出発点からの距離・ばねから見た力（implied）
    for l in saved(r):
        for k in ("travel=", "force=", "front_steer_deg=", "disp=", "dtmean="):
            assert k in l, (k, l)
    assert all("implied=heave=F:" in l for l in saved(r) if state_of(l.split()[1]) in FORCE_STATES)
    # log-<tag>.csv には 4 隅の力の列を後ろに足した（summarize._load は見出しで読む）
    lp = tmp_path / "log-T.csv"
    lp.write_text(r["log_csv"])
    d = summarize._load(lp)
    assert d is not None and {"force_lf", "force_rf", "force_lr", "force_rr", "w3_travel"} <= set(d)
    assert d["force_lr"].max() > 1000 and d["force_lr"].min() < -1000


@pytest.mark.parametrize("opt,why", [("noforce", "skip bump: physics.addForce missing"),
                                     ("notallowed", "skip bump: physics.allowed()=false"),
                                     ("notravel", "skip bump: no rest travel")])
def test_without_the_force_call_the_force_states_are_skipped(tmp_path, opt, why):
    """力の API が無い・使えない・travel が読めない（測らずに押さない）ときは、力の 4 状態を飛ばし、止まったままのフルロックは撮って終わる。"""
    r = probe_sim.run(tmp_path / "o", duration=180, **{opt: True})
    assert r["complete"] and "all done" in r["log"] and "timeout" not in r["log"]
    assert why in r["log"] and r["log"].count("skip ") == 4
    assert r["shots"] == NOFORCE27 and r["force_calls"] == 0 and r["force_calls_after_finish"] == 0


def test_force_call_that_throws_is_released_and_not_used_again(tmp_path):
    r = probe_sim.run(tmp_path / "o", duration=180, throwforce=True)
    assert r["complete"] and "all done" in r["log"]
    assert [a[0] for a in aborts(r)] == ["bump"] and "force call failed" in aborts(r)[0][1]
    assert r["log"].count("skip ") == 3 and "skip droop: force call failed" in r["log"]
    assert r["shots"] == NOFORCE27 and r["force_calls"] == 0


def test_moving_more_than_1_m_aborts_and_the_run_finishes(tmp_path):
    """力を加えている間に車が 1 m より動いたら、力をやめ（次の呼び出しをしない）、ブレーキのまま次の状態へ。動いたままなので
    残りの状態も入口で打ち切られ、最後まで進んで終わる。"""
    r = probe_sim.run(tmp_path / "o", duration=180, slide=True)
    assert r["complete"] and "all done" in r["log"] and "timeout" not in r["log"]
    a = aborts(r)
    assert a[0][0] == "bump" and a[0][1].startswith("moved 1.0") and [x[0] for x in a] == STATES[1:] + STEER_STATES
    assert not [x for x in r["force_times"] if x > a[0][2]]           # 最初の打ち切りの後、一度も押していない
    assert r["max_dist"] < 1.05 and r["shots"][:5] == ALL35[:5]


def test_roll_over_20_deg_aborts_each_force_state(tmp_path):
    r = probe_sim.run(tmp_path / "o", duration=180, tilt=True)
    assert r["complete"] and "all done" in r["log"]
    a = aborts(r)
    assert [x[0] for x in a] == ["bump", "droop", "roll_left", "roll_right"] and all(x[1].startswith("roll 2") for x in a)
    no_force_after_aborts(r)
    assert r["shots"] == NOFORCE27 and r["force_calls_after_finish"] == 0


def test_lifting_the_car_aborts(tmp_path):
    """1 回の呼び出しが思ったより強く効く（gain 3）と、引き上げで車が浮く。0.20 m で打ち切り、残りは続ける。"""
    r = probe_sim.run(tmp_path / "o", duration=180, gain=3.0)
    assert r["complete"] and "all done" in r["log"]
    assert any(x[0] == "droop" and x[1].startswith("lifted") for x in aborts(r))
    no_force_after_aborts(r)
    assert r["max_lift"] < 0.25
    assert r["shots"] == [s for s in ALL47 if state_of(s) != "droop"]


def test_errors_at_full_lock_move_on(tmp_path):
    """フルロックで例外が 3 回続いたら、その状態をあきらめて次へ（時間切れを待たない）。ハンドル角の段の ±270° も同じ。"""
    r = probe_sim.run(tmp_path / "o", duration=180, throwlock=True)
    assert r["complete"] and "timeout" not in r["log"] and "all done" in r["log"]
    assert "error: lock_left steer -> next state" in r["log"] and "error: lock_right steer -> next state" in r["log"]
    assert "error: steer_p270 steer -> next state" in r["log"] and "error: steer_m270 steer -> next state" in r["log"]
    assert r["shots"] == ALL35[:25] + STEER12[:8]


def test_wheel_look_error_does_not_stop_the_photos(tmp_path):
    """車輪の look を読むと例外が出る場合も、舵角の記録を諦めるだけで 35 枚撮る（フルロックは 4 秒待って撮る）。"""
    r = probe_sim.run(tmp_path / "o", duration=180, badlook=True)
    assert r["complete"] and r["shots"] == ALL47 and len(rows(r)) == 140
    assert "ctlerr" not in r["log"] and "lock_left photos at front_steer_deg=nan after 4.0 s" in r["log"]


def test_missing_body_still_finishes(tmp_path):
    r = probe_sim.run(tmp_path / "a", duration=180, nobody=True)
    assert r["shots"] == ALL47 and "BODY_HIDE_UNAVAILABLE" in r["log"]


def test_no_screenshot_callback_ends_at_the_time_limit(tmp_path):
    r = probe_sim.run(tmp_path / "o", nocb=True, duration=60)
    assert r["complete"] and "timeout state=" in r["log"] and r["force_calls_after_finish"] == 0


def test_steer_photos_from_the_drivers_seat(tmp_path):
    """フルロックの後、ハンドルを 0・+20・+40・+90・+270・−270°（＋が右、ctl.steer = 角度 / 270）にして、角度がそろってから
    運転席の視点で 2 枚ずつ撮る。cockpit は AC の運転席のカメラ（掴んだカメラを使わない）、eyedown は目からハンドル中心へ向けた掴んだカメラ。
    車体も運転手も隠さない。止まったまま、ブレーキ 1、力は加えない。"""
    r = probe_sim.run(tmp_path / "o", duration=180)
    assert r["complete"] and r["shots"][35:] == STEER12
    info = r["shot_info"][35:]
    assert [i["steer"] for i in info] == [d for d in STEER_DEG for _ in range(2)]       # 作り物の car.steer = ctl.steer × 270
    for name, i in zip(STEER12, info):
        assert not i["body_hidden"] and not i["driver_hidden"] and i["kmh"] < 0.01 and i["brake"] == 1, name
        if name.endswith("_cockpit"):
            assert i["fov"] == -1 and i["cam_mode"] == 1, name                           # 掴んだカメラなし・Cockpit に切り替えた
        else:
            assert i["fov"] == 60, name
            assert all(abs(a - b) < 0.01 for a, b in zip(i["cam_pos"], (0, 1.218, -0.039))), (name, i["cam_pos"])
            assert i["cam_look"][1] < -0.45 and i["cam_look"][2] > 0.8, (name, i["cam_look"])   # 前の下（約 30°）へ
    for st, d in zip(STEER_STATES, STEER_DEG):
        assert "%s photos at steer_deg=%.1f (target %d)" % (st, d, d) in r["log"]
    for name, d in zip(STEER12, [d for d in STEER_DEG for _ in range(2)]):
        line = [l for l in r["log"].splitlines() if l.startswith("saved %s " % name)]
        assert len(line) == 1 and " steer_deg=%.1f " % d in line[0] and "force=none" in line[0], name
    st = [x for x in r["force_times"] if x > 0]
    assert r["force_calls_after_finish"] == 0 and st                                      # 力は力の 4 状態だけ
    assert not [l for l in rows(r) if l.split(",")[1].startswith("steer_")]


# --- steer モード（susp に足すと 180 秒を超えるので分けた）: 力を加えずに、ハンドル角 25 段 × 2 枚と、回しながらの eyedown の連写 ---
STEER_MODE_DEG = [0, 36, 38, 40, 42, 44, 50, -36, -38, -40, -42, -44, -50,
                  120, 130, 140, 210, 220, 230, -120, -130, -140, -210, -220, -230]
STEER_MODE_STATES = ["steer_%s%03d" % ("m" if d < 0 else "p", abs(d)) for d in STEER_MODE_DEG]
STEER50 = ["%s_%s" % (st, c) for st in STEER_MODE_STATES for c in ("cockpit", "eyedown")]
SWEEP73 = ["sweep_%03d_eyedown" % k for k in range(73)]
SWEEP_DPS, SWEEP_DT = 60, 0.25


def sweep_angle(u):
    """回した量 u（度）から、0 → +270 → −270 → 0 の道のりの上のハンドル角（Lua の sweepAngle）。"""
    return u if u <= 270 else (540 - u if u <= 810 else (u - 1080 if u <= 1080 else 0))


def sweep_saved(r):
    """連写の saved の行を {名前: {キー: 値}} にする。"""
    out = {}
    for l in r["log"].splitlines():
        if l.startswith("saved sweep_"):
            f = l.split()
            out[f[1]] = {k: float(v) for k, v in (x.split("=", 1) for x in f[3:])}
    return out


def test_steer_mode_takes_the_angles_and_the_sweep(tmp_path):
    """steer: 0°・±36〜50°・±120〜140°・±210〜230° の 25 段を cockpit と eyedown で 2 枚ずつ、続けて連写 73 枚。力は加えず、
    止まったまま、ブレーキ 1、車体と運転手は隠さない。susp の csv は作らない。150 秒の上限に余裕を残して終わる。"""
    r = probe_sim.run(tmp_path / "o", mode="steer", duration=150)
    assert r["complete"] and r["shots"] == STEER50 + SWEEP73
    assert "ctlerr" not in r["log"] and "abort" not in r["log"] and "sweep skip" not in r["log"] and "all done" in r["log"]
    assert "sweep done: 73 photos, 0 slots skipped" in r["log"]
    assert r["sim_s"] < 110                                                  # 2026-11-29: 95.4 秒
    assert r["force_calls"] == 0 and r["susp_csv"] == ""
    assert all(i["kmh"] < 0.01 and i["brake"] == 1 and not i["body_hidden"] and not i["driver_hidden"] for i in r["shot_info"])
    assert r["max_dist"] < 0.01 and r["min_gear"] == 0
    assert [i["steer"] for i in r["shot_info"][:50]] == [d for d in STEER_MODE_DEG for _ in range(2)]
    for st, d in zip(STEER_MODE_STATES, STEER_MODE_DEG):
        assert "%s photos at steer_deg=%.1f (target %d)" % (st, d, d) in r["log"]
    for name, i in zip(r["shots"], r["shot_info"]):
        if name.endswith("_eyedown"):                                       # 連写も含め、目からハンドル中心へ向けた掴んだカメラ
            assert i["fov"] == 60 and all(abs(a - b) < 0.01 for a, b in zip(i["cam_pos"], (0, 1.218, -0.039))), name
        else:
            assert i["fov"] == -1 and i["cam_mode"] == 1, name


def test_steer_mode_sweep_turns_at_a_constant_rate(tmp_path):
    """連写: 撮った瞬間の car.steer は、0.25 秒ごとの枠の時刻の道のり（60°/秒）の角度と 1 フレーム分（1°）の差で合い、
    0 → +270 → −270 → 0 の区間ごとに単調で、±270 に届き、最後は 0。撮影の間隔は 0.25 秒（枠を飛ばさない）。
    saved の行に枠の時刻・指令の角度・撮った瞬間と知らせが来た時の car.steer・その間の最長のフレームがある。"""
    r = probe_sim.run(tmp_path / "o", mode="steer", duration=150)
    sv = sweep_saved(r)
    assert list(sv) == SWEEP73
    steer = [i["steer"] for i in r["shot_info"][50:]]
    for k, (name, s) in enumerate(zip(SWEEP73, steer)):
        x = sv[name]
        assert x["slot_t"] == pytest.approx(k * SWEEP_DT) and x["sweep_t"] == pytest.approx(k * SWEEP_DT, abs=0.02), name
        assert x["target_deg"] == pytest.approx(sweep_angle(x["sweep_t"] * SWEEP_DPS), abs=0.2), name
        assert abs(s - sweep_angle(k * SWEEP_DT * SWEEP_DPS)) <= 2.0 and x["steer_deg"] == pytest.approx(s, abs=0.05), (name, s)
        assert {"cb_steer_deg", "cb_after", "max_dt", "disp"} <= set(x), name
    assert steer[:19] == sorted(steer[:19]) and steer[18:55] == sorted(steer[18:55], reverse=True) and steer[54:] == sorted(steer[54:])
    assert max(steer) >= 268 and min(steer) <= -268 and abs(steer[-1]) <= 1.01
    t = [sv[n]["t"] for n in SWEEP73]
    assert all(b - a == pytest.approx(SWEEP_DT, abs=0.02) for a, b in zip(t, t[1:]))


def test_steer_mode_sweep_with_long_screenshot_frames(tmp_path):
    """撮影のたびに次のフレームが 0.25 秒かかっても、角度は時刻だけで決まるので連写は 18 秒で終わる（間に合わない枠は飛ばして記録）。"""
    r = probe_sim.run(tmp_path / "o", mode="steer", duration=150, hitch=True)
    assert r["complete"] and r["shots"][:50] == STEER50 and "all done" in r["log"] and "timeout" not in r["log"]
    m = re.search(r"sweep done: (\d+) photos, (\d+) slots skipped, ([\d.]+) s", r["log"])
    assert m and int(m.group(1)) + int(m.group(2)) == 73 and float(m.group(3)) < 18.5
    assert r["shots"][50:] == sorted(r["shots"][50:]) and r["shots"][-1] == "sweep_072_eyedown"
    assert r["sim_s"] < 140 and r["force_calls"] == 0


def test_steer_mode_without_screenshot_callback_ends_at_the_time_limit(tmp_path):
    r = probe_sim.run(tmp_path / "o", mode="steer", nocb=True, duration=60)
    assert r["complete"] and "timeout state=" in r["log"] and r["force_calls_after_finish"] == 0



def test_night_drive_lamp_shots(tmp_path):
    """夜の drive（NIGHT=1）: 走り終わりの後、オートパイロットを切ってブレーキを踏んだ写真（lamp_brake_*）と、離してサイドブレーキで
    止めた写真（lamp_off_*）を後ろのカメラ（rear）で撮り、ライトを消して（lamp_dark_*）運転席の計器が消えることも撮る。
    ふつうの撮影にも rear が入る。saved の行に実測のブレーキと前照灯の状態。"""
    r = probe_sim.run(tmp_path / "n", mode="drive", duration=10, night=True)
    assert r["complete"], r["log"][-2000:]
    shots = dict(zip(r["shots"], r["shot_info"]))
    for n in ("still_rear", "end_rear", "lamp_brake_rear", "lamp_brake_chase", "lamp_brake_front34", "lamp_off_rear",
              "lamp_off_chase", "lamp_off_cockpit", "lamp_dark_cockpit", "lamp_dark_rear", "lamp_dark_chase",
              "lamp_reverse_rear", "lamp_reverse_chase"):
        assert n in shots, (n, r["shots"])
    assert r["shots"].index("lamp_brake_rear") < r["shots"].index("lamp_off_rear") < r["shots"].index("lamp_dark_rear") \
        < r["shots"].index("lamp_reverse_rear")
    # 後退灯の段: リバース（gear -1）に入ってから撮る。それより前の段は前進のギアのまま
    gear = {l.split()[1]: int(l.split(" gear=")[1].split()[0]) for l in r["log"].splitlines() if l.startswith("saved lamp_")}
    assert gear["lamp_reverse_rear"] == -1 and gear["lamp_reverse_chase"] == -1 and gear["lamp_dark_rear"] != -1, gear
    assert shots["lamp_brake_rear"]["brake"] >= 0.9 and shots["lamp_off_rear"]["brake"] <= 0.05
    assert "lamperr" not in r["log"] and "ctlerr" not in r["log"]
    assert all(" brake=" in l and " headlights=" in l for l in r["log"].splitlines() if l.startswith("saved lamp_"))
    # lamp_dark はライトを消して撮る（計器の照明が消えることを見る）。それより前はライトが点いている
    hl = {l.split()[1]: l.split(" headlights=")[1].split()[0] for l in r["log"].splitlines() if l.startswith("saved lamp_")}
    assert {n for n, v in hl.items() if v == "false"} == {"lamp_dark_cockpit", "lamp_dark_rear", "lamp_dark_chase",
                                                         "lamp_reverse_rear", "lamp_reverse_chase"}, hl


def test_day_drive_has_no_lamp_shots(tmp_path):
    r = probe_sim.run(tmp_path / "d", mode="drive", duration=10)
    assert r["complete"] and not any(n.startswith("lamp_") for n in r["shots"]), r["shots"]
    assert "still_rear" in r["shots"] and "end_rear" in r["shots"]       # 昼も後ろを撮る（依頼 04e の赤いレンズ）
