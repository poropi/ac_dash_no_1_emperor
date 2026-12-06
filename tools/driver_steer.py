"""ハンドルを回すときの腕の動き（steer.ksanim）を作る。持ち替え（片手が離れて、別の位置を握り直す）を入れる。

  python3 tools/driver_steer.py --kn5 build/driver/dash_emperor_driver.kn5 --out build/dash_emperor/animations/steer.ksanim
  （--lock の既定は車のハンドルが回る片側の角度 PHYS["steer_lock_wheel"] = 270（driver3d.ini の LOCK と同じ。動きの範囲）、
   --down の既定は tools/cockpit_points.py の GRIP_DOWN_DEG（下がる側の手が握っていられる、中立から片側の角度）、
   --frames の既定は 1 コマ 1° になる 2·lock + 1、--cockpit の既定は tools/cockpit_points.py）

出典: ~/Documents/develop/ac_kanachu_bus/tools/driver_steer.py（腕の解き方・肘の向き・手首の取り残しの上限・コマの向きはそのまま）。
持ち替えは、Kunos の運転手（ks_mazda_mx5_nd の steer.ksanim）の動きを読み取った型（docs/progress/m3_steer_regrip.md）を、
この車のハンドルと運転手の大きさに合わせて計算で作り直したもの（Kunos のコマの値は使っていない）。

座った姿勢（driver_pose.solve_seated）を土台に、コマごとにハンドルの回転角 θ（運転手から見て時計回りが正 = 右へ切る）を決める。
手ごとの「握りの角度」φ = 座った握り点から、ハンドルの軸（wheel_center を通り wheel_axis の向き）まわりに回した角度（時計回り正）。
  - 握っている手（grip）: φ = θ − k（k はその手が握り直した所で決まる定数。中立から最初に離すまでは k = 0 = 座った姿勢の握り）。
    手（手首と向き・指）を座った姿勢から軸まわりに φ 回した所に置く。手はハンドルと一緒に回る。
  - 滑らせている手（slide）: θ − k が窓（下記）の外へ出たら、手は窓の端の φ のまま世界に対して止まり、リムに載せたままハンドルが
    手の中を回る（Kunos の型と、2026-11-29 まで承認されていた ±40° で止める版と同じ見え方）。持ち替えの前に下の方から上へ、握った形のまま
    リムの上を滑らせて上がる区間もこれ（Free の t0〜ts）。
  - 離れている手（free）: 離れている区間の進み u（0〜1）で、
      浮き = sin(πu) × (外 LIFT_OUT（手の位置での半径の外向き = 手のひらの側）+ 手前 LIFT_BACK（運転手の側、軸の逆向き）)、
      指 = 浮き sin(πu) が FINGER_OPEN_FROM を超えたら開き始め、FINGER_OPEN_FULL で FINGER_OPEN まで開き切る（finger_open）、
      握りの角度 = 最初と最後の FREE_HOLD は離した・握り直す角度のまま、その間を smoothstep で移る
    （先に指を開いて外・手前へ抜いてから回し、回し終えてから降ろして握る。手袋は管の全周を包んでいるので、抜く前に回すと指が管を通る）。
腕は driver_pose の 2 本骨 IK（肘は座った姿勢と同じ逃げ方向、曲げは MIN_BEND 以上）で、毎コマ座った姿勢から解く
（前のコマに依存しないので、同じ θ には同じ姿勢。AC は角度でコマを選ぶので、切って戻すと同じ道を逆にたどる）。
腕・手・指（RIG_Arm_* の子孫）以外の骨は全コマで座った姿勢のまま。胴・鎖骨は動かさない。

持ち替えの時期（regrip_plan、_plan_side）: 片側ずつ（右へ切る θ > 0 と左へ切る θ < 0）に、中立から順に決める。
  - 手ごとの「握っていられる φ の窓」: 下へ回る向きは GRIP_DOWN_DEG まで（腕と腿・膝・腹のすき間 10 mm。tools/cockpit_points.py）、
    上へ回る向きは届く区間（grip_arcs: 手首の取り残し STOP_MISS 以下・肘の曲げ MIN_BEND 以上）の端から UP_MARGIN 手前まで（UP_CAP で頭打ち）。
    右手は φ ∈ [−上, +下]、左手は φ ∈ [−下, +上]（右へ切ると右手が下がり左手が上がる。左へ切るとその逆）。窓の端に着いた手は滑らせる。
  - 持ち替えは片側 REGRIPS_PER_SIDE 回。窓の端に先に着いた手（下がる手）から交互に、もう片方の手が握って回るのが終わる所で新しい握りが
    始まるように置く。1 回でリムから離れているのは FREE_MAX 以内で、速さ（動く φ ÷ ハンドルの角度）は FREE_SPEED 以下、その中で
    いちばん遠くを握り直す。下がる向きの φ が LIFT_FROM_DOWN より下から離す手は、先に握った形のままそこまで滑らせて上がる
    （低い所で手前へ引くと肘が座席の縁へ寄るため）。握り直す位置はスポークの根元から SPOKE_CLEAR_DEG 以上離す。
  - 片手は必ずリムに載っている（2 本の手が同時に離れない）。|θ| ≤ GRIP_DOWN_DEG では両手が握り、±lock では両手がリムに載っている。
  - 右へ切る側と左へ切る側は左右の鏡（同じ規則で決まる。左右の窓がわずかに違えば時期もわずかに違う）。
AC は driver3d.ini の LOCK を超えた角度でコマを端で止めず 2·LOCK ごとに折り返すので（2026-11-29 試走 susp_drift_20261129_203116）、
LOCK は車のハンドルの片側の角度にする。
"""
import argparse
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import driver_pose as dp  # noqa: E402
import ksanim  # noqa: E402
from driver_skeleton import BONES  # noqa: E402

FRAME0_SIGN = +1            # コマ 0 の向き: +1 = 時計回り（右）いっぱい。ゲームで逆なら -1 にする
MIN_BEND = 15.5             # 握りを続けられる肘の曲げの下限（度。試験の 15° に余裕を持たせる）
# 握りを続けられる手の取り残し（m）の上限。2026-11-26 改訂: 指を曲げて管を包む握りでは、手が目標から外れると
# 指と手のひらが管にめり込む（第 2 回の握りで、端のコマのめり込みは判定 0.02 m で 14.7 mm、0.005 m で 7.0 mm、0.002 m で 3.8 mm）。
STOP_MISS = 0.002

# ---------- 持ち替え ----------
UP_MARGIN = 6.0             # 上がる向きは、届く区間の端からこれだけ手前で離す（度。端では肘が伸び切る）
UP_CAP = 90.0               # 上がる向きの窓の頭打ち（度。腕の長い模型でも、Kunos と同じく 90° あたりまでで持ち替える）
REGRIP_OVERLAP = 5.0        # 前の持ち替えで握り直してから、次の手が離れるまでの最小のハンドルの角度（度）
# 持ち替えの回数と長さ（片側）。手が浮いたまま止まる見え方を減らすため（コーディネーター 2026-11-29: |θ| ≤ 270 で離れている角度の合計
# 25% 以下、1 回 30° 以内、片側 2〜3 回が目安）、窓の端に着いた手はリムに載せたまま手の中でハンドルを滑らせ、持ち替えは片側 2 回だけにする。
# 片側の離れは 2 × 30 = 60°（270° の 22%）。
REGRIPS_PER_SIDE = 2
FREE_MAX = 30.0             # 1 回の持ち替えで手がリムから離れているハンドルの角度の上限（度）
FREE_FRACTION_MAX = 0.25    # |θ| ≤ lock で、どちらかの手がリムから離れている角度の割合の上限
# 離れた手の速さの上限: 離れている間に動く握りの角度 ÷ ハンドルの角度。角度は区間の中ほど 1 − 2·FREE_HOLD = 80% で smoothstep に
# 動くので、速さの山は平均の 1.5 / 0.8 = 1.875 倍。1.6 で山は 3.0 °/°。手は外へ LIFT_OUT 浮いて回る（手のひらの円の半径 0.19 m
# + 0.04 m）ので、ハンドル 1° あたり約 12.1 mm。Kunos の離れた手の速さの最大（ハンドル 1° あたり約 12.8 mm、
# docs/progress/m3_steer_regrip.md）を超えない。30° で 48° 動かせる。
FREE_SPEED = 1.6
FREE_MIN = 24.0             # 離れている区間の最短（ハンドルの角度、度）。浮く量 約 72 mm を sin で上げ下げする速さの山 π·72/24 ≈ 9.4 mm/° を抑える
TRAVEL_MIN = 20.0           # 握り直しで動く握りの角度の最短（度。スポークを避けて縮めるときの下限）
SHIFT_MAX = 15              # スポークを避けるために、握り直す進みを前後へずらす最大（度）
END_MARGIN = 5.0            # ±lock の手前これだけまでに握り直し終える（±lock では両手が握る）
SPOKE_CLEAR_DEG = 25.0      # 握り直した手（手袋の幅 ±約 16°）がスポーク（幅 ±約 10°）の根元から離れる角度（度）
# 離れた手の浮き（m）と指の開き。手袋は管の全周を包んでいるので、手のひらを外・手前へ抜きながら指を開かないと指が管を通る。
# 右手 φ = 30° で、外 0.03〜0.06・手前 0.03〜0.06・指の開き 0.6〜1.0・開き始め／開き切りの浮き を掃いて選んだ
# （外 0.04・手前 0.06・開き 1.0・浮き 0.2 で開き始め 0.7 で開き切り: 管への入り込みは最大 3.4 mm（握りの許容 6 mm 以内）、
# 浮きが 0.7 以上の間は管から 18.9 mm 以上。開きを 0.8 にすると 6.4 mm しか離れない）。手と管の関係は握りの角度によらず同じ。
LIFT_BACK = 0.06            # 離れた手がリムから手前（運転手の側、軸の逆向き）へ浮く最大 [m]
LIFT_OUT = 0.04             # 離れた手がリムから外（手の位置での半径の外向き = 手のひらの側）へ浮く最大 [m]
# 浮かせてよい高さ: 下がる向きの φ がこれより下（大きい）所から手前へ LIFT_BACK 引くと、肘が座席のシェルの縁へ寄る
# （右手 φ = 50° で 0.9 mm、40° で 1.2 mm、30° で 1.5 mm。20° で 10.7 mm、15° 以下で 10 mm 超）。手前を 40 mm に減らすと座席は空くが、
# 指が管から抜けない（入り込み 7.5 mm 以上）。そこで、これより下から離す手は、握った形のままリムの上を LIFT_FROM_DOWN まで滑らせて上がってから浮かせる。
LIFT_FROM_DOWN = 15.0
RIM_SLIDE_SPEED = 2.0       # リムの上を滑らせて上がる速さ（握りの角度 ÷ ハンドルの角度）。smoothstep の山 3.0 °/°（約 10 mm/°）
FINGER_OPEN = 1.0           # 離れた手の指を開く最大（握りの曲げを戻す割合。0 = 握ったまま、1 = レストのまっすぐ）
FINGER_OPEN_FROM = 0.2      # 浮き（0〜1）がこれを超えたら指を開き始め、
FINGER_OPEN_FULL = 0.7      # ここで開き切る
FREE_HOLD = 0.1             # 離れている区間の最初と最後のこの割合は握りの角度を動かさない（先に浮かせてから回す・回し終えてから握る）
NEUTRAL_CLOCK = {"R": 90.0, "L": 270.0}     # 中立の握りの、ハンドルに対する時計の位置（運転手から見て 12 時から時計回り、度）


def _ctx(seated, cockpit):
    c = np.array(cockpit["wheel_center"], dtype=float)
    axis = dp.unit(np.array(cockpit["wheel_axis"], dtype=float))
    W0 = {n: np.asarray(m).T for n, m in dp.fk(seated).items()}          # 列ベクトル規約の世界行列
    arms = {}
    for a in "LR":
        arm, fore, hand, _ = dp.side_bones(a)
        shoulder_x = dp.pos(W0[arm])[0] - c[0]
        arms[a] = (arm, fore, hand, dp.ARM_POLE * np.array([np.sign(shoulder_x) or 1.0, 1.0, 1.0]))
    return c, axis, W0, arms


def lift_offset(c, axis, W0, hand, phi_deg, lift):
    """離れた手を浮かせる量（m、世界）: lift·(LIFT_OUT·手首の位置での半径の外向き + LIFT_BACK·手前)。"""
    if lift <= 0:
        return None
    R = dp.rot_axis(axis, np.radians(phi_deg))
    d = R @ (dp.pos(W0[hand]) - c)
    rad = dp.unit(d - np.dot(d, axis) * axis)
    return lift * (LIFT_OUT * rad - LIFT_BACK * axis)


def _solve_hand(c, axis, W0, spec, phi_deg, B=None, offset=None):
    """握り点を座った姿勢の位置から軸まわりに phi 度回した所（offset を渡すとさらにその分ずらした所）へ手を置く。
    B（世界行列）を書き換え、(取り残し m, 肘の曲げ度, B) を返す。"""
    arm, fore, hand, pole = spec
    B = {n: M.copy() for n, M in W0.items()} if B is None else B
    R = dp.rot_axis(axis, np.radians(phi_deg))
    target = c + R @ (dp.pos(W0[hand]) - c)                              # 手首も握り点と同じ円の上を回る
    if offset is not None:
        target = target + offset
    miss = dp._two_bone_chain(B, arm, fore, hand, target, pole, MIN_BEND)
    dp._repose(B, hand, dp.about(R @ W0[hand][:3, :3] @ B[hand][:3, :3].T, dp.pos(B[hand])))   # 手の向きもハンドルと一緒に回る
    v1, v2 = dp.pos(B[arm]) - dp.pos(B[fore]), dp.pos(B[hand]) - dp.pos(B[fore])
    bend = 180.0 - float(np.degrees(np.arccos(np.clip(np.dot(v1, v2) / np.linalg.norm(v1) / np.linalg.norm(v2), -1, 1))))
    return float(miss), bend, B


def grip_arcs(seated, cockpit, step=1.0):
    """手ごとに、座った握り点から回して届く（取り残し ≤ STOP_MISS、肘の曲げ ≥ MIN_BEND）リムの角度の連続区間 (最小, 最大)。"""
    c, axis, W0, arms = _ctx(seated, cockpit)
    res = {}
    for a, spec in arms.items():
        def ok(phi):
            miss, bend, _ = _solve_hand(c, axis, W0, spec, phi)
            return miss <= STOP_MISS and bend >= MIN_BEND - 1e-6
        if not ok(0.0):
            raise dp.UnreachableError("手がリムに届かない: 座った握り点に %s 側の手が届かない" % a)
        lim = []
        for sg in (-1.0, 1.0):
            phi = 0.0
            while abs(phi) < 360.0 and ok(phi + sg * step):
                phi += sg * step
            lim.append(phi)
        res[a] = tuple(lim)
    return res


def frame_angle(i, lock_deg, frames):
    """コマ i のハンドルの角度（度、時計回り正）: θ_i = FRAME0_SIGN·(lock − 2·lock·i/(frames−1))。"""
    return FRAME0_SIGN * (lock_deg - 2 * lock_deg * i / (frames - 1))


def frames_for(lock_deg):
    """1 コマ 1° になるコマ数（2·lock + 1）。lock = 270 で 541 コマ。"""
    return int(round(2 * lock_deg)) + 1


# ---------- 持ち替えの計画 ----------
@dataclass(frozen=True)
class Free:
    """手 hand の持ち替え（t は符号付きのハンドルの角度、|t0| ≤ |ts| < |t1|）:
    t0〜ts は握った形のままリムの上を phi0 から phis へ滑らせて上がり（リムに載っている）、ts〜t1 はリムから離れて phis から phi1 へ移り、
    t1 で phi1 を握り直す。滑らせない持ち替えは ts = t0・phis = phi0。"""
    hand: str
    t0: float
    t1: float
    phi0: float
    phi1: float
    ts: float = None
    phis: float = None

    @property
    def lift_t0(self):
        return self.t0 if self.ts is None else self.ts

    @property
    def lift_phi0(self):
        return self.phi0 if self.phis is None else self.phis


def grip_windows(arcs, down_deg, up_margin=UP_MARGIN, up_cap=UP_CAP):
    """手 -> 握っていられる φ の窓 (最小, 最大)。右手は [−上, +下]、左手は [−下, +上]。"""
    def up(v):
        return min(abs(v), up_cap) - up_margin
    return {"R": (-up(arcs["R"][0]), min(down_deg, arcs["R"][1])),
            "L": (-min(down_deg, -arcs["L"][0]), up(arcs["L"][1]))}


def _spoke_ok(hand, wheel_clock, spokes, clear):
    """握り直した手がハンドルに対して載る時計の位置が、スポークから clear 以上離れているか、中立の握りと同じ位置か。"""
    def gap(x, y):
        return abs((x - y + 180.0) % 360.0 - 180.0)
    if gap(wheel_clock, NEUTRAL_CLOCK[hand]) <= 1.0:
        return True
    return all(gap(wheel_clock, s) >= clear for s in spokes)


@dataclass(frozen=True)
class Plan:
    """持ち替えの計画: 離れている区間の並びと、手ごとの握っていられる φ の窓（窓の外へ行く角度では、手は窓の端でリムに載せたまま滑る）。"""
    frees: tuple
    windows: dict

    def __iter__(self):
        return iter(self.frees)

    def __len__(self):
        return len(self.frees)


def _plan_side(s, windows, lock, spokes, regrips=REGRIPS_PER_SIDE):
    """片側（s = +1 右へ切る、−1 左へ切る）の持ち替え。進み t = s·θ（0〜lock）で考える。
    両手は中立から窓の端まで握って回り、端に着いたらリムに載せたまま滑る（その手は世界に対して止まり、ハンドルが手の中を回る）。
    持ち替えは regrips 回。先に窓の端に着いた手（下がる手）から交互に、もう片方の手が握って回るのが終わる進みに、新しい握りが始まる
    （ハンドルを回す手が途切れにくい）ように置く。1 回は FREE_MAX 以内・速さ FREE_SPEED 以下で、動かす量はその中でいちばん大きく、
    握り直す位置はスポークから SPOKE_CLEAR_DEG 以上離す（だめなら動かす量を 1° ずつ減らす）。離す進みは、その手が窓の端に着いた後で、
    前の持ち替えが終わって REGRIP_OVERLAP 後より後。立たなければ None。"""
    lim = {h: (w[1] if s > 0 else w[0]) for h, w in windows.items()}         # 進む向きの窓の端（ここから滑る）
    far = {h: (w[0] if s > 0 else w[1]) for h, w in windows.items()}         # 握り直す側の端
    ge = {h: abs(lim[h]) for h in "LR"}                                      # その手が握って回るのが終わる進み
    cover = max(ge.values())
    last_end = 0.0
    out = []
    for _ in range(regrips):
        h = min("LR", key=lambda x: ge[x])
        dsg = 1.0 if h == "R" else -1.0                          # 右手は +φ、左手は −φ が下（9 時・3 時から下へ）
        phis = lim[h] - dsg * max(0.0, dsg * lim[h] - LIFT_FROM_DOWN)   # 下の方から離す手は LIFT_FROM_DOWN まで滑らせて上がる
        Fs = abs(phis - lim[h]) / RIM_SLIDE_SPEED
        best = None
        for travel in np.arange(min(FREE_SPEED * FREE_MAX, abs(phis - far[h])), TRAVEL_MIN - 1e-9, -1.0):
            F = float(np.clip(travel / FREE_SPEED, FREE_MIN, FREE_MAX))
            phi1 = phis - s * travel
            for shift in sorted(range(-SHIFT_MAX, SHIFT_MAX + 1), key=abs):     # 握り直す進みを前後にずらしてスポークを避ける
                t0 = max(cover - F - Fs + shift, ge[h], last_end + REGRIP_OVERLAP if out else 0.0)
                ts = t0 + Fs
                t1 = ts + F
                if t1 > lock - END_MARGIN:
                    continue
                if _spoke_ok(h, NEUTRAL_CLOCK[h] + phi1 - s * t1, spokes, SPOKE_CLEAR_DEG):
                    best = (float(travel), t0, ts, t1, phi1)
                    break
            if best is not None:
                break
        if best is None:
            return None if not out else out
        travel, t0, ts, t1, phi1 = best
        out.append(Free(h, s * t0, s * t1, lim[h], phi1, s * ts, phis))
        ge[h] = t1 + abs(lim[h] - phi1)
        cover = max(cover, ge[h])
        last_end = t1
    return out


def regrip_plan(arcs, lock_deg, down_deg, spokes=(90.0, 180.0, 270.0)):
    """持ち替えの計画（Plan）。_plan_side で片側ずつ決める。"""
    windows = grip_windows(arcs, down_deg)
    for w in windows.values():
        if not (w[0] < 0 < w[1]):
            raise dp.UnreachableError("中立の握りが握っていられる窓 %s の中に無い" % (w,))
    out = []
    for s in (1, -1):
        p = _plan_side(s, windows, lock_deg, spokes)
        if p is None:
            raise dp.UnreachableError("持ち替えの計画が立たない（窓 %s、lock %g、向き %+d）" % (windows, lock_deg, s))
        out += p
    return Plan(tuple(out), windows)


def finger_open(lift):
    """浮き（0〜1）での指の開き（握りの曲げを戻す割合）。"""
    return FINGER_OPEN * float(np.clip((lift - FINGER_OPEN_FROM) / (FINGER_OPEN_FULL - FINGER_OPEN_FROM), 0.0, 1.0))


def _smooth(u):
    return u * u * (3.0 - 2.0 * u)


def hand_state(plan, hand, theta, with_state=False):
    """ハンドルの角度 theta での手 hand の (φ, 離れている区間の進み u（離れていなければ None）)。
    with_state=True なら 3 つ目に状態 "grip"（ハンドルと一緒に回る）・"slide"（窓の端でリムに載せたまま、ハンドルが手の中を滑る）・
    "free"（リムから離れている）を返す。離れている区間の両端（u = 0・1）は "grip" か "slide"。"""
    lo, hi = plan.windows[hand]
    s = 1.0 if theta >= 0 else -1.0
    base_t, base_phi = 0.0, 0.0
    for f in sorted((f for f in plan.frees if f.hand == hand and f.t0 * s > 0), key=lambda f: abs(f.t0)):
        if abs(theta) <= abs(f.t0):
            break
        if abs(theta) < abs(f.lift_t0):                                       # リムの上を握ったまま滑らせて上がる
            w = (abs(theta) - abs(f.t0)) / (abs(f.lift_t0) - abs(f.t0))
            phi = f.phi0 + (f.lift_phi0 - f.phi0) * _smooth(w)
            return (phi, None, "slide") if with_state else (phi, None)
        if abs(theta) < abs(f.t1):
            u = (abs(theta) - abs(f.lift_t0)) / (abs(f.t1) - abs(f.lift_t0))
            v = float(np.clip((u - FREE_HOLD) / (1.0 - 2.0 * FREE_HOLD), 0.0, 1.0))
            phi = f.lift_phi0 + (f.phi1 - f.lift_phi0) * _smooth(v)
            return (phi, u, "free" if u > 0 else ("grip" if lo <= phi <= hi else "slide")) if with_state else (phi, u)
        base_t, base_phi = abs(f.t1), f.phi1
    raw = base_phi + s * (abs(theta) - base_t)
    phi = float(np.clip(raw, lo, hi))
    state = "grip" if lo - 1e-9 <= raw <= hi + 1e-9 else "slide"
    return (phi, None, state) if with_state else (phi, None)


def free_flags(plan, lock_deg, frames):
    """手 -> コマごとの「リムから離れている」（0 < u < 1）。"""
    out = {a: [] for a in "LR"}
    for i in range(frames):
        th = frame_angle(i, lock_deg, frames)
        for a in "LR":
            u = hand_state(plan, a, th)[1]
            out[a].append(u is not None and 0.0 < u < 1.0)
    return out


def _finger_locals(seated, a, w, deltas):
    """a 側の指の骨の相対行列（行ベクトル規約）: 握りの曲げを w の割合だけ戻す（delta^(−w) @ 座った姿勢の 3x3）。"""
    from scipy.spatial.transform import Rotation
    out = {}
    for n in dp.finger_bones(a):
        M = np.array(seated[n], dtype=float)
        if w > 0:
            back = Rotation.from_rotvec(-w * Rotation.from_matrix(deltas[n]).as_rotvec()).as_matrix()
            M[:3, :3] = back @ M[:3, :3]
        out[n] = M
    return out


def build_steer(seated, rest, cockpit, lock_deg=90.0, frames=101, down_deg=None, plan=None):
    """骨名 -> コマ列（ksanim.Frame）。BONES の 56 本すべてを入れる。rest は互換のため受ける（使わない）。
    down_deg（下がる側の手が握っていられる角度）の既定は cockpit_points.GRIP_DOWN_DEG。plan を渡すとその持ち替えを使う。"""
    import cockpit_points
    if frames < 2:
        raise ValueError("コマ数は 2 以上")
    down_deg = cockpit_points.GRIP_DOWN_DEG if down_deg is None else down_deg
    c, axis, W0, arms = _ctx(seated, cockpit)
    if plan is None:
        plan = regrip_plan(grip_arcs(seated, cockpit), lock_deg, down_deg, cockpit_points.STEER_SPOKE_CLOCK_DEG)
    deltas = dp.load_grip_fingers()
    moving = []
    for spec in arms.values():
        moving += [n for n in dp._desc(spec[0]) if n not in moving]
    tracks = {n: [] for n, _ in BONES}
    for i in range(frames):
        th = frame_angle(i, lock_deg, frames)
        B = {n: M.copy() for n, M in W0.items()}
        fingers = {}
        for a, spec in arms.items():
            phi, u = hand_state(plan, a, th)
            lift = 0.0 if u is None else float(np.sin(np.pi * u))
            _solve_hand(c, axis, W0, spec, phi, B, lift_offset(c, axis, W0, spec[2], phi, lift))
            if lift > 0:
                fingers.update(_finger_locals(seated, a, finger_open(lift), deltas))
        for n, p in BONES:
            if n in fingers:
                local = fingers[n]
            elif n in moving:
                local = (np.linalg.inv(B[p]) @ B[n]).T
            else:
                local = np.asarray(seated[n])
            tracks[n].append(ksanim.from_matrix(local))
    return tracks


def plan_text(plan):
    """持ち替えの計画を 1 行ずつの文字に（手・離す角度・握り直す角度・握りの角度の移り）。"""
    name = {"R": "右手", "L": "左手"}
    out = []
    for f in sorted(plan, key=lambda f: (f.t0 < 0, abs(f.t0))):
        slide = "" if f.lift_t0 == f.t0 else "ハンドル %+.0f〜%+.1f° で φ %+.0f° から %+.0f° へリムの上を滑らせて上がり、" % (
            f.t0, f.lift_t0, f.phi0, f.lift_phi0)
        out.append("%s: %sハンドル %+.1f° で φ %+.0f° を離し、%+.1f° で φ %+.0f° を握り直す（離れている %.0f°、ハンドルに対して %.0f°）"
                   % (name[f.hand], slide, f.lift_t0, f.lift_phi0, f.t1, f.phi1, abs(f.t1 - f.lift_t0),
                      (NEUTRAL_CLOCK[f.hand] + f.phi1 - f.t1) % 360))
    return out


def main():
    import cockpit_points
    import physics
    ap = argparse.ArgumentParser()
    ap.add_argument("--kn5", required=True)
    ap.add_argument("--cockpit", default=None, help="取付点の JSON（既定は tools/cockpit_points.py）")
    ap.add_argument("--out", required=True)
    ap.add_argument("--lock", type=float, default=float(physics.PHYS["steer_lock_wheel"]),
                    help="動きの範囲の片側の角度（度）。driver3d.ini の LOCK と同じ値。コマ 0〜最後が +lock〜−lock")
    ap.add_argument("--down", type=float, default=cockpit_points.GRIP_DOWN_DEG,
                    help="下がる側の手が握っていられる、中立から片側の角度（度）。その先は持ち替える")
    ap.add_argument("--frames", type=int, default=None, help="コマ数（既定は 1 コマ 1° の 2·lock + 1）")
    ap.add_argument("--grip-deg", type=float, default=dp.GRIP_DEG)
    a = ap.parse_args()
    rest, eye_local, toe = dp.load_driver(a.kn5)
    cockpit = dp.load_cockpit(a.cockpit)
    try:
        seated = dp.solve_seated(rest, cockpit, eye_local, a.grip_deg, toe=toe)
        frames = a.frames or frames_for(a.lock)
        plan = regrip_plan(grip_arcs(seated, cockpit), a.lock, a.down, cockpit_points.STEER_SPOKE_CLOCK_DEG)
        tracks = build_steer(seated, rest, cockpit, a.lock, frames, a.down, plan)
    except dp.UnreachableError as e:
        sys.exit("driver_steer: " + str(e))
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    ksanim.write(tracks, a.out)
    print("wrote", a.out, "bones", len(tracks), "frames", frames, "lock", a.lock, "down", a.down)
    for line in plan_text(plan):
        print(" ", line)


if __name__ == "__main__":
    main()
