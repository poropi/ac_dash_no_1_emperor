"""座った姿勢を解いて driver_base_pos.knh を書く。

  python3 tools/driver_pose.py --kn5 build/driver/dash_emperor_driver.kn5 --out build/dash_emperor/driver_base_pos.knh
  （--cockpit X.json で取付点を差し替えられる。既定は tools/cockpit_points.driver_cockpit()）

出典: ~/Documents/develop/ac_kanachu_bus/tools/driver_pose.py。骨の行列の扱い・腕と脚の IK・握り（手のひらを管の外に置き、指は
.blend のフレーム 2 の曲げ）はそのまま。ダッシュ１号エンペラーの寝た席に合わせて、腰と上体の決め方を変えた（下の 1・2）。

入力: 運転手 kn5 の種類 1 のノード（骨名 -> 親からの相対行列。kn5 と同じ行ベクトル規約: 世界 = 自分 @ 親、平行移動は 4 行目）と、
ヘルメットの位置から出したモデルの目（driver_eye.eye_offset）、取付点（kn5 座標）。出力: 骨名 -> 親からの相対行列 4x4（同じ規約、拡大なしの剛体）。

方法（世界座標で解く。各骨の回転は「今の向きからの最小回転」か、左右の軸 x まわりの回転）:
 1. 腰: 置き場の骨（cockpit_points.DRIVER_HIP_BONE。依頼 03c・04b（案 A）とも DRIVER:RIG_Center = 作者の「リグの配置点」）の原点を取付点 hip
    （cockpit_points.DRIVER_HIP）に置く。
    動かすのは平行移動だけ（バスの「座面の上 0.10 m・前後 ±0.24 m を探す」はやめた。腰の位置は運転席の作者が決める）。
    RIG_Center（このモデルでは股関節の中点 RIG_Hips の 35 mm 前・120 mm 下にある着座用の基準）は回さない。
 2. 上体: 背もたれが鉛直から約 61° 寝た席なので、バスの「胸で −6〜20° 前傾」では頭がキャノピーを突き抜ける。1 つの角度で
    寝かせても合わない（骨盤の関節から肩までは、運転席の作者の取付点では 0.414 m、モデルのレストでは 0.503 m）。
    背骨を 2 本の骨（RIG_Hips: 骨盤の関節 -> 胸、RIG_Cest: 胸 -> 肩）として、左右の肩の関節の中点を取付点 shoulder
    （cockpit_points.DRIVER_SHOULDER。作者の「腰・肩・頭と踏み面に合わせる」の肩）に置く角度を余弦定理で解く
    （左右の軸 x まわりだけ。2 つの解のうち、胸で前へ曲げる側 = 背骨を反らさない側を取る）。
    首（RIG_Nek）から上は世界の向きをレストのまま（AC の軸 = 単位行列）に戻す。AC は driver3d.ini の [HEAD_MOVEMENT] で RIG_Nek を
    そのローカルの軸のまわりに回すので、首が上体と一緒に寝ると「顔を向ける」はずの回転が傾きになる（神奈中バス MOD 2026-11-26）。
    そのうえで頭（RIG_Head 以下）を平行移動して、モデルの目（driver_eye.eye_offset）を取付点 eye（DRIVER_EYE）に置く。
    首に重みを持つ体の頂点は無い（首の肌は頭の骨の固定メッシュ DRIVER:NECK）ので、首 -> 頭のずれを動かしても体は変形しない。
 3. 握り: リムの真上から grip_deg（90 = 9 時と 3 時）〜 GRIP_MAX_DEG の、左右対称の角度のうち、両腕が肘を MIN_ELBOW_BEND 以上
    曲げたまま届くいちばん上を選ぶ。手のひらの中心 = 手首の骨と中指の付け根の中点。左右は骨名でなく肩の位置の近さで割り当てる。
    - 手のひらの中心の目標は、管の中心線から grip_offset_dir（外向きを運転手の側の法線へ GRIP_TAU_DEG 倒した向き）へ
      (rim_tube_radius + PALM_HALF_THICKNESS) ずらした点（= grip_circle の「握りの円」の上）。
    - 手の向き: 小指の付け根から人差し指の付け根への向きをリムの接線（リムの上の向き）に、手のひらを管へ向け、
      そこから手の座標で GRIP_TILT_DEG だけ回す。指の骨は tools/driver_grip_fingers.json の回転（.blend の握りのフレーム 2）で曲げる。
 4. 腕・脚は 2 本の骨の解析的 IK（余弦定理）。肘は下と外、膝は前と上へ逃がす。靴の爪先（toe_offsets）をペダルの踏面の中央へ
    （左足 = pedal_left = クラッチ、右足 = pedal_right = アクセル）。運転席の作者の検査の「対応する踏み面には靴底の先が触れる」に合わせた
    （バスは足の骨の原点 = 母指球を踏面に置いた。この車の踏面は前にあり、母指球を置くと脚が 2〜4 cm 届かない）。足の向きはレストのまま。
 5. 世界行列から親からの相対行列を作る。
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import knh as knhmod  # noqa: E402
from cockpit_points import DRIVER_HIP_BONE as HIP_BONE  # noqa: E402
from driver_skeleton import BONES  # noqa: E402

PARENT = dict(BONES)
CHILDREN = {}
for _n, _p in BONES:
    CHILDREN.setdefault(_p, []).append(_n)

P = "DRIVER:"
CENTER, CEST, NEK, HEAD = P + "RIG_Center", P + "RIG_Cest", P + "RIG_Nek", P + "RIG_Head"
HAND_TOLERANCE = 0.02                        # 手のひらの中心と目標（握りの円の上の点）の距離の許容 (m)。超えたらエラー
PALM_HALF_THICKNESS = 0.0163                 # 手のひらの厚みの半分 (m)（神奈中バス MOD の値。GLOVES の手のひらの法線方向の幅の半分）
# 手のひらを置く向き GRIP_TAU_DEG（管の中心線から手のひらの中心へのずれ = 外向きの半径方向を、リムの面の法線の運転手の側へ倒す角度。
# 0 = リムの面の中で外、90 = 管の運転手の側）と、手の向きの追加の回転 GRIP_TILT_DEG（度、手の座標: 指の付け根の並びのまわり,
# 手のひらの法線のまわり, 指の向きのまわり）。
# 選び方（2026-11-29、この車の運転手とハンドル。神奈中バス MOD と同じ測り方）: 本物の GLOVES の頂点を書き出したバインド行列で動かし、
#   θ = 0・±90° で、τ を 0〜90° の 10° 刻み、回転を各 −60〜60° の 15° 刻みで総当たりし（7,290 組）、よい所を 5° 刻みで詰めた。
#   手袋のめり込み ≤ 4 mm・親指のめり込み ≤ 0.5 mm・両手とも指の頂点が 20 個以上管の表面から 10 mm 以内、を満たす組のうち、
#   θ = 0 の手首の折れ（前腕と手首→中指の付け根の角度）が最小のもの: τ 0°・(0, 45, 15) で手首 1.1°、めり込み 2.7 mm、親指 0 mm。
#   τ 0 は「手のひらはリムの外側」で、.blend の握り（9 時・3 時を外側から包み、親指を内側へ回す。design/driver/report.md）と同じ向き。
#   バスの τ 75°・(−55, 15, −20) はほぼ水平なバスのハンドル用で、この車ではめり込み 10.5 mm・手首 48° になる。
GRIP_TAU_DEG = 0.0
GRIP_TILT_DEG = (0.0, 45.0, 15.0)
GRIP_FINGERS_JSON = Path(__file__).resolve().parent / "driver_grip_fingers.json"
MIN_ELBOW_BEND = 16.0                        # 肘の曲げの下限 (度)。試験の 15° に余裕を持たせる
GRIP_DEG = 90.0                              # 握りたいいちばん上の角度（真上から。90 = 9 時と 3 時。.blend の握りも 9 時・3 時）
GRIP_MAX_DEG = 110                           # 握る角度の下限（大きいほど下）
PEDAL_PITCH = np.radians(0.0)                # 足を踏面に載せるときの爪先の下げ角（0 = レストの足の向き。足首は踏面の 0.145 m 後ろ）
ARM_POLE = np.array([0.5, -1.0, 0.0])        # 肘の逃げ方向（下へ。外向きは肩の側で符号をそろえる）
KNEE_POLE = np.array([0.0, 1.0, 1.0])        # 膝の逃げ方向（前と上）
# 靴底の点（レストの世界、kn5: x 左・y 上・z 前）。運転席の作者の着座（design/driver/scripts/seated_pose.py の
# sole = Vector((sign*.119, .100, 0))、Blender の +x 右）で、作者はこの点を踏み面の中央に置いた（足首の目標 = 踏み面 + 足首の回転 @ (踵 − 靴底)）。
SOLE_REST = {"L": (0.119, 0.0, 0.100), "R": (-0.119, 0.0, 0.100)}




# ---------- 行列の基本（内部は列ベクトル規約: 世界 = 親 @ 自分、平行移動は 4 列目） ----------
def rot_between(a, b):
    """ベクトル a を b に回す最小回転（3x3）。"""
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    v = np.cross(a, b)
    c = float(np.dot(a, b))
    if c < -1 + 1e-9:
        ax = np.cross(a, [1, 0, 0])
        if np.linalg.norm(ax) < 1e-6:
            ax = np.cross(a, [0, 1, 0])
        ax /= np.linalg.norm(ax)
        return 2 * np.outer(ax, ax) - np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K / (1 + c)


def _frame(u, v):
    """2 本のベクトル u, v から正規直交の 3x3（列 = u の向き、u に直交化した v、その外積）。"""
    e1 = unit(u)
    e2 = unit(v - np.dot(v, e1) * e1)
    return np.column_stack([e1, e2, np.cross(e1, e2)])


def rot_axis(axis, ang):
    axis = axis / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K


def about(R, p):
    """点 p のまわりの回転 R（4x4）。"""
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = p - R @ p
    return M


def unit(v):
    return v / np.linalg.norm(v)


def world_of(local_col, names=None):
    W = {}
    for n, p in BONES:
        W[n] = local_col[n] if p is None else W[p] @ local_col[n]
    return W


def fk(local):
    """親からの相対行列（行ベクトル規約）-> 世界行列（同じ規約）。"""
    W = world_of({n: np.asarray(m).T for n, m in local.items()})
    return {n: m.T for n, m in W.items()}


def _desc(b):
    out = [b]
    for c in CHILDREN.get(b, []):
        out += _desc(c)
    return out


def _repose(B, b, delta):
    for d in _desc(b):
        B[d] = delta @ B[d]


class UnreachableError(RuntimeError):
    pass


def pos(M):
    return M[:3, 3].copy()


def side_bones(arm):
    """腕の骨 (Arm, ForeArm, Hand, Middle1)。arm は 'L' / 'R'。"""
    hand = P + "RIG_HAND_" + arm
    middle = next(c for c in CHILDREN[hand] if "Middle" in c)
    return P + "RIG_Arm_" + arm, P + "RIG_ForeArm_" + arm, hand, middle


def finger_bones(arm):
    """指の骨 = RIG_HAND_<arm> の子孫の HAND_* の骨（RIG_HAND 自身は含まない）。"""
    hand = P + "RIG_HAND_" + arm
    return [n for n in _desc(hand) if n != hand and n.startswith(P + "HAND_")]


def load_grip_fingers(path=None):
    """骨名 -> 3x3（行ベクトル規約の、親からの相対の回転の差。新しい 3x3 = delta @ レストの 3x3）。"""
    doc = json.loads(Path(path or GRIP_FINGERS_JSON).read_text(encoding="utf-8"))
    return {n: np.array(m, dtype=float) for n, m in doc["deltas"].items()}


def curl_fingers(local, deltas):
    """親からの相対行列（行ベクトル規約）の指の骨に、握りの回転を掛けたものを返す（骨の原点のまわり、平行移動はそのまま）。"""
    out = dict(local)
    want = set(finger_bones("L")) | set(finger_bones("R"))
    if set(deltas) != want:
        raise ValueError("grip_fingers.json の骨が指の骨と違う: %s" % sorted(set(deltas) ^ want))
    for n, d in deltas.items():
        M = np.array(local[n], dtype=float)
        M[:3, :3] = d @ M[:3, :3]
        out[n] = M
    return out


def hand_frame(B, arm):
    """手の座標（列ベクトル規約の世界行列 B から）: f = 手首→中指の付け根、l = 小指の付け根→人差し指の付け根（f に直交化）、
    palm = 手のひらの側（f, l に直交）。左手は f×l、右手は −f×l が手のひらの側（手の掌側・甲側の向きは左右で鏡）。"""
    _, _, hand, middle = side_bones(arm)
    kids = CHILDREN[hand]
    index = next(c for c in kids if "Index" in c)
    pinkie = next(c for c in kids if "Pinkie" in c)
    f = unit(pos(B[middle]) - pos(B[hand]))
    l = pos(B[index]) - pos(B[pinkie])
    l = unit(l - np.dot(l, f) * f)
    return f, l, np.cross(f, l) * (1.0 if arm == "L" else -1.0)


def grip_up_normal(cockpit):
    """リムの面の法線のうち、運転手の側（+y の成分を持つ側）の単位ベクトル。"""
    n = unit(np.array(cockpit["wheel_axis"], dtype=float))
    return -n if n[1] < 0 else n


def grip_offset_dir(cockpit, radial):
    """管の中心線から手のひらの中心へ向かう単位ベクトル: 外向きの半径方向を、運転手の側の法線へ GRIP_TAU_DEG 倒したもの。"""
    tau = np.radians(GRIP_TAU_DEG)
    return np.cos(tau) * radial + np.sin(tau) * grip_up_normal(cockpit)


def grip_circle(cockpit):
    """握りの円（手のひらの中心の目標が乗る円）の (中心, 法線, 半径)。管の中心線の円を、管の半径 + 手のひらの厚みの半分だけ
    grip_offset_dir の向きへずらした円（法線はリムと同じ）。"""
    off = cockpit["rim_tube_radius"] + PALM_HALF_THICKNESS
    tau = np.radians(GRIP_TAU_DEG)
    c = np.array(cockpit["wheel_center"], dtype=float) + off * np.sin(tau) * grip_up_normal(cockpit)
    return c, unit(np.array(cockpit["wheel_axis"], dtype=float)), cockpit["rim_radius"] + off * np.cos(tau)


def palm_center(W, arm):
    """手のひらの中心 = 手首の骨と中指の付け根の中点（W は世界行列、規約は行・列どちらでも）。"""
    _, _, hand, middle = side_bones(arm)
    return (pos_any(W[hand]) + pos_any(W[middle])) / 2


def pos_any(M):
    M = np.asarray(M)
    return M[3, :3].copy() if _is_row(M) else M[:3, 3].copy()


def _is_row(M):
    return abs(M[3, 3] - 1) < 1e-6 and np.allclose(M[:3, 3], 0) and not np.allclose(M[3, :3], 0)


def two_bone(S, T, u, l, pole):
    """肩 S・目標 T・長さ u, l・逃げ方向 pole から、関節の位置を余弦定理で求める。届かないときは T を手前に丸める。"""
    d = np.linalg.norm(T - S)
    d = float(np.clip(d, abs(u - l) + 1e-4, u + l - 1e-4))
    e = unit(T - S)
    a = (u * u - l * l + d * d) / (2 * d)
    h = np.sqrt(max(u * u - a * a, 0.0))
    pd = pole - np.dot(pole, e) * e
    if np.linalg.norm(pd) < 1e-6:
        pd = np.cross(e, [1.0, 0.0, 0.0])
    return S + a * e + h * unit(pd), S + d * e


def _two_bone_chain(B, b1, b2, end, target, pole, min_bend=0.0):
    """b1（付け根）・b2（関節）の 2 本で、end の骨の原点を target に置く（B を書き換える）。"""
    target0 = target
    S = pos(B[b1])
    u = np.linalg.norm(pos(B[b2]) - S)
    l = np.linalg.norm(pos(B[end]) - pos(B[b2]))
    if min_bend:     # 肘を伸ばしきらない: 届く距離を曲げ角 min_bend の分だけ短くする
        dmax = np.sqrt(u * u + l * l - 2 * u * l * np.cos(np.radians(180.0 - min_bend)))
        if np.linalg.norm(target - S) > dmax:
            target = S + unit(target - S) * dmax
    E, T = two_bone(S, target, u, l, pole)
    _repose(B, b1, about(rot_between(pos(B[b2]) - S, E - S), S))
    _repose(B, b2, about(rot_between(pos(B[end]) - E, T - E), E))
    return float(np.linalg.norm(target0 - T))    # 届かなかった距離


# ---------- 本体 ----------
def rim_points(cockpit, grip_deg, sign=None, radius=None):
    """リムの管の中心線上の、真上（面の中の上向き）から grip_deg の左右の 2 点。sign=±1 なら片側の 1 点だけ。
    radius を渡すと、中心線の代わりに同じ面・同じ中心のその半径の円の上の点。"""
    c = np.array(cockpit["wheel_center"])
    n = unit(np.array(cockpit["wheel_axis"]))
    up = np.array([0.0, 1.0, 0.0])
    ip = up - np.dot(up, n) * n                  # リムの面の中の「真上」
    if np.linalg.norm(ip) < 1e-6:
        ip = np.array([0.0, 0.0, 1.0]) - n[2] * n
    ip = unit(ip)
    lat = np.cross(n, ip)
    g = np.radians(grip_deg)
    r = cockpit["rim_radius"] if radius is None else radius
    return [c + r * (np.cos(g) * ip + sg * np.sin(g) * lat) for sg in ((1.0, -1.0) if sign is None else (sign,))], n


def shoulder_mid(B):
    """左右の肩の関節（RIG_Arm_L / R の原点）の中点。"""
    return (pos(B[P + "RIG_Arm_L"]) + pos(B[P + "RIG_Arm_R"])) / 2


def solve_spine(B0, target):
    """骨盤の関節を原点に置いた体 B0（列ベクトル規約の世界行列）で、背骨（RIG_Hips: 骨盤の関節 -> 胸、RIG_Cest: 胸 -> 肩）を
    x まわりに a, b 度曲げて、左右の肩の関節の中点を target（体の座標）に置く (a, b, 届かなかった距離)。+ は上体が前へ倒れる向き。
    余弦定理の 2 つの解のうち、b（胸の曲げ）が大きい側 = 背骨を反らさない側を取る。"""
    h, c0, s0 = pos(B0[P + "RIG_Hips"]), pos(B0[CEST]), shoulder_mid(B0)
    yz = lambda v: np.array([v[1], v[2]])
    v1, v2, g = yz(c0 - h), yz(s0 - c0), yz(np.asarray(target, dtype=float) - h)
    l1, l2 = np.linalg.norm(v1), np.linalg.norm(v2)
    ang = lambda a, b: float(np.degrees(np.arctan2(a[0] * b[1] - a[1] * b[0], np.dot(a, b))))   # a から b へ（y -> z が +）
    d = float(np.clip(np.linalg.norm(g), abs(l1 - l2) + 1e-6, l1 + l2 - 1e-6))
    e = g / np.linalg.norm(g)
    along = (l1 * l1 - l2 * l2 + d * d) / (2 * d)
    hgt = np.sqrt(max(l1 * l1 - along * along, 0.0))
    perp = np.array([-e[1], e[0]])
    best = None
    for sg in (1.0, -1.0):
        j = along * e + sg * hgt * perp
        a = ang(v1, j)
        r = np.radians(a)
        v2r = np.array([np.cos(r) * v2[0] - np.sin(r) * v2[1], np.sin(r) * v2[0] + np.cos(r) * v2[1]])
        b = ang(v2r, d * e - j)
        if best is None or b > best[1]:
            best = (a, b)
    return best[0], best[1], float(np.linalg.norm(g) - d)


def spine_pose(B0, a, b, eye_local=None, eye_target=None):
    """B0 の背骨を a, b 度曲げ、首から上をレストの世界の向き（AC の軸 = 単位行列）に戻した世界行列（列ベクトル規約）。
    eye_target（体の座標）を渡すと、頭（RIG_Head とその子）を平行移動して、モデルの目（頭の骨の原点 + eye_local）をそこに置く。
    首の骨（RIG_Nek）の向きは変えないので、AC が [HEAD_MOVEMENT] で回す首の軸は鉛直のまま。動くのは首 -> 頭のずれの向き（長さはほぼ同じ）。"""
    B = {n: M.copy() for n, M in B0.items()}
    hips = P + "RIG_Hips"
    _repose(B, hips, about(rot_axis(np.array([1.0, 0.0, 0.0]), np.radians(a)), pos(B[hips])))
    _repose(B, CEST, about(rot_axis(np.array([1.0, 0.0, 0.0]), np.radians(b)), pos(B[CEST])))
    _repose(B, NEK, about(B0[NEK][:3, :3] @ B[NEK][:3, :3].T, pos(B[NEK])))     # 首から上はレストの向き
    if eye_target is not None:
        move = np.eye(4)
        move[:3, 3] = np.asarray(eye_target, dtype=float) - (pos(B[HEAD]) + np.asarray(eye_local, dtype=float))
        _repose(B, HEAD, move)
    return B


def solve_seated(rest, cockpit, eye_local, grip_deg=GRIP_DEG, report=None, fingers=None, toe=None):
    """座った姿勢を解く。eye_local: 頭の骨の原点からモデルの目へのずれ（レストの世界の向き = 頭の骨のローカル、driver_eye.eye_offset）。
    toe: {"L"/"R": 足の骨（RIG_Foot）の原点から靴の爪先へのずれ（レストの世界の向き）}（toe_offsets）。爪先をペダルの踏面の中央に置く。
    None なら足の骨の原点を踏面に置く（神奈中バス MOD と同じ）。
    grip_deg は握りたいいちばん上の角度（真上から）。そこから GRIP_MAX_DEG まで、届くいちばん上を選ぶ。

    report に dict を渡すと、grip_deg（選んだ握り角）・spine_deg（背骨の曲げ (RIG_Hips, RIG_Cest)、前が正）・shoulder_miss_m（肩の中点が
    取付点 shoulder に届かなかった距離）・neck_stretch_m（目を取付点 eye に置くために首 -> 頭のずれの長さが変わった量）・legs_on_pedals・
    elbow_bend_deg（L, R）・hand_miss_m（L, R）・leg_miss_m（L, R）を入れる。
    fingers: 指の握りの回転（load_grip_fingers の形）。None なら tools/driver_grip_fingers.json を読む。
    """
    fingers = load_grip_fingers() if fingers is None else fingers
    L0 = {n: np.asarray(rest[n], dtype=float).T for n, _ in BONES}
    W0 = world_of(L0)
    B0 = {n: M.copy() for n, M in W0.items()}
    shift = pos(B0[HIP_BONE])
    for n in B0:
        B0[n][:3, 3] -= shift                      # 置き場の骨を原点に
    t = np.array(cockpit["hip"], dtype=float)      # 置き場の骨の行き先（平行移動だけ）
    c_w = np.array(cockpit["wheel_center"], dtype=float)
    axis = unit(np.array(cockpit["wheel_axis"], dtype=float))
    a_sp, b_sp, shoulder_miss = solve_spine(B0, np.array(cockpit["shoulder"], dtype=float) - t)
    B = spine_pose(B0, a_sp, b_sp, eye_local, np.array(cockpit["eye"], dtype=float) - t)
    neck = float(np.linalg.norm(pos(B[HEAD]) - pos(B[NEK])) - np.linalg.norm(pos(B0[HEAD]) - pos(B0[NEK])))

    off = cockpit["rim_tube_radius"] + PALM_HALF_THICKNESS
    top = rim_points(cockpit, 0.0, 1.0)[0][0] - c_w         # リムの面の中の「真上」

    def grip(a, sign, g):
        """リムの g 度の点の上（握りの円の上）に a 側の手のひらの中心を置くときの (点, 手の回転, 手首の目標)。体座標。"""
        arm, fore, hand, middle = side_bones(a)
        c_b = c_w - t
        pc = rim_points(cockpit, g, sign)[0][0] - t             # 管の中心線の点
        radial = unit(pc - c_b - np.dot(pc - c_b, axis) * axis)
        odir = grip_offset_dir(cockpit, radial)
        pt = pc + off * odir
        tang = np.cross(axis, radial)
        if np.dot(tang, top) < 0:                      # 付け根の並びはリムの上の向き（人差し指が上）
            tang = -tang
        f0, l0, p0 = hand_frame(B, a)
        palm = -odir                                   # 手のひらを管へ
        hs = 1.0 if a == "L" else -1.0                 # 右手は左手の鏡: 軸が鏡に映るので回す角度は逆
        f1 = np.cross(tang, palm) * hs
        tb, tn, tf = hs * np.radians(GRIP_TILT_DEG)
        Rt = rot_axis(f1, tf) @ rot_axis(palm, tn) @ rot_axis(tang, tb)
        Rh = Rt @ np.column_stack([f1, tang, palm]) @ np.column_stack([f0, l0, p0]).T
        return pt, Rh, pt - Rh @ ((pos(B[middle]) - pos(B[hand])) / 2)

    def reach_ok(a, sign, g):
        arm, fore, hand, _ = side_bones(a)
        u, l = np.linalg.norm(pos(B[fore]) - pos(B[arm])), np.linalg.norm(pos(B[hand]) - pos(B[fore]))
        dmax = np.sqrt(u * u + l * l - 2 * u * l * np.cos(np.radians(180.0 - MIN_ELBOW_BEND)))
        return np.linalg.norm(grip(a, sign, g)[2] - pos(B[arm])) <= dmax

    chosen = None
    for g in np.arange(float(grip_deg), GRIP_MAX_DEG + 0.01, 1.0):
        sh = {a: pos(B[side_bones(a)[0]]) + t for a in "LR"}
        pl, pr = (rim_points(cockpit, g, sg)[0][0] for sg in (1.0, -1.0))
        sgn = {"L": 1.0, "R": -1.0} if (np.linalg.norm(sh["L"] - pl) + np.linalg.norm(sh["R"] - pr)
                                       <= np.linalg.norm(sh["L"] - pr) + np.linalg.norm(sh["R"] - pl)) \
            else {"L": -1.0, "R": 1.0}
        if all(reach_ok(a, sgn[a], g) for a in "LR"):
            chosen = (g, sgn)
            break
    if chosen is None:
        raise UnreachableError("手がリムに届かない: 握り角 %g〜%g° のどれでも、肘の曲げ %g° 以上で両手がリムに届かない"
                               "（ハンドルが遠い、または腕が短い）" % (grip_deg, GRIP_MAX_DEG, MIN_ELBOW_BEND))
    g, sgn = chosen
    rep = {"grip_deg": float(g), "spine_deg": [float(a_sp), float(b_sp)], "shoulder_miss_m": float(shoulder_miss),
           "neck_stretch_m": neck}
    # 腕
    for a in "LR":
        arm, fore, hand, middle = side_bones(a)
        _, Rh, T = grip(a, sgn[a], g)
        pole = ARM_POLE * np.array([np.sign(pos(B[arm])[0] + t[0] - c_w[0]) or 1.0, 1.0, 1.0])
        R_lean = B[hand][:3, :3].copy()
        miss = _two_bone_chain(B, arm, fore, hand, T, pole, MIN_ELBOW_BEND)
        _repose(B, hand, about(Rh @ R_lean @ B[hand][:3, :3].T, pos(B[hand])))   # 手の向きを絶対値で決める
        rep.setdefault("hand_miss_m", {})[a] = float(miss)
        if miss > HAND_TOLERANCE:
            raise UnreachableError("手がリムに届かない: %s 側の手が %.3f m 外れた" % (a, miss))
    # 脚: 左足はクラッチ、右足はアクセル
    Rp = rot_axis(np.array([1.0, 0.0, 0.0]), PEDAL_PITCH)    # 爪先を下げる（+x まわりの正は +z 側が下）
    legs_ok = True
    side = {"L": "left", "R": "right"}
    for a, key in (("L", "pedal_left"), ("R", "pedal_right")):
        leg, shin, hill, foot = (P + "RIG_Leg_" + a, P + "RIG_Shin_" + a, P + "RIG_Hill_" + a, P + "RIG_Foot_" + a)
        R_lean = B[hill][:3, :3].copy()
        if "ankle_" + side[a] in cockpit:
            # 作者の着座の関節へ: 足首を目標に 2 本骨で解き、膝は作者の膝の側へ逃がす。足の向きは、レストの
            # 「足首→母指球」と「足首→靴底の点 SOLE_REST」が、作者の「足首→母指球」と「足首→踏み面の中央」に重なる回転
            # （作者は靴底の点を踏み面の中央に置いた。2 組の長さと間の角はレストと作者で同じ: 0.1446 m・0.1532 m・11.36°）
            T = np.array(cockpit["ankle_" + side[a]], dtype=float) - t
            knee = np.array(cockpit["knee_" + side[a]], dtype=float) - t
            miss = _two_bone_chain(B, leg, shin, hill, T, knee - pos(B[leg]))
            ball = np.array(cockpit["ball_" + side[a]], dtype=float) - t
            sole_goal = np.array(cockpit[key], dtype=float) - t
            sole0 = np.array(SOLE_REST[a]) - shift
            R = _frame(ball - pos(B[hill]), sole_goal - pos(B[hill])) @ _frame(pos(B0[foot]) - pos(B0[hill]), sole0 - pos(B0[hill])).T
            _repose(B, hill, about(R @ B0[hill][:3, :3] @ B[hill][:3, :3].T, pos(B[hill])))
            rep.setdefault("knee_miss_m", {})[a] = float(np.linalg.norm(pos(B[shin]) - knee))
            rep.setdefault("ball_miss_m", {})[a] = float(np.linalg.norm(pos(B[foot]) - ball))
        else:
            tip = np.zeros(3) if toe is None else np.asarray(toe[a], dtype=float)
            T = np.array(cockpit[key], dtype=float) - t - Rp @ (pos(B[foot]) - pos(B[hill]) + tip)
            miss = _two_bone_chain(B, leg, shin, hill, T, KNEE_POLE)
            _repose(B, hill, about(Rp @ R_lean @ B[hill][:3, :3].T, pos(B[hill])))
        rep.setdefault("leg_miss_m", {})[a] = float(miss)
        legs_ok = legs_ok and miss <= 0.005
    rep["legs_on_pedals"] = bool(legs_ok)
    Wf = {}
    for n, _ in BONES:
        M = B[n].copy()
        M[:3, 3] += t                               # 剛体の動きだけ（拡大はしない）
        Wf[n] = M
    Wf["DRIVER:DRIVER"] = W0["DRIVER:DRIVER"]
    out = {}
    for n, p in BONES:
        out[n] = (L0[n] if p is None else np.linalg.inv(Wf[p]) @ Wf[n]).T.copy()
    out = curl_fingers(out, fingers)               # 指を曲げて握る（手首・中指の付け根の位置は変わらない）
    if report is not None:
        report.update(rep)
        report["elbow_bend_deg"] = elbow_bends(fk(out))
    return out



def elbow_bends(W):
    """肘の曲げ（伸ばしきりを 0° とする）。W は世界行列（行ベクトル規約）。"""
    res = {}
    for a in "LR":
        arm, fore, hand, _ = side_bones(a)
        v1, v2 = W[arm][3, :3] - W[fore][3, :3], W[hand][3, :3] - W[fore][3, :3]
        res[a] = 180.0 - float(np.degrees(np.arccos(np.clip(np.dot(v1, v2) / np.linalg.norm(v1) / np.linalg.norm(v2), -1, 1))))
    return res


def torso_lean_deg(W):
    """腰から首への向きの、鉛直からの前傾（前が正）。"""
    v = W[P + "RIG_Nek"][3, :3] - W[P + "RIG_Hips"][3, :3]
    return float(np.degrees(np.arctan2(v[2], v[1])))


def to_knh(local):
    """骨名 -> 親からの相対行列 から、BONES の木の形の KnhNode を作る。"""
    nodes = {n: knhmod.KnhNode(n, tuple(float(x) for x in np.asarray(local[n]).reshape(16))) for n, _ in BONES}
    root = None
    for n, p in BONES:
        if p is None:
            root = nodes[n]
        else:
            nodes[p].children.append(nodes[n])
    return root


def rest_from_kn5(path):
    import kn5io
    k = kn5io.read(path)
    got = {n.name: np.array(n.matrix, dtype=float).reshape(4, 4) for n in kn5io.walk(k.root) if n.cls == 1}
    return {n: got[n] for n, _ in BONES}



BOOTS_MATERIAL = "driver_boots"           # 靴のマテリアル名の頭（骨で動くマテリアルは末尾に _skinned が付く）


def toe_offsets(k, rest):
    """靴の爪先: 左右それぞれ、靴（BOOTS_MATERIAL の骨で動くメッシュ）のうち x がその側の頂点の、いちばん前（+z）の点から、
    足の骨（RIG_Foot_<L/R>）の原点へのずれ（レストの世界の向き）。靴が無ければ None。"""
    import kn5io
    W = fk(rest)
    pts = [np.frombuffer(n.vertices, "<f4").reshape(-1, 19)[:, :3].astype(float) for n in kn5io.walk(k.root)
           if n.cls == 3 and k.materials[n.matid].name.startswith(BOOTS_MATERIAL)]
    if not pts:
        return None
    v = np.vstack(pts)
    out = {}
    for a, side in (("L", v[:, 0] > 0), ("R", v[:, 0] < 0)):      # kn5 の +x が運転手の左
        m = v[side]
        out[a] = m[m[:, 2].argmax()] - W[P + "RIG_Foot_" + a][3, :3]
    return out


def bake_neck(k, rest, seated, neck_name=None):
    """首の部品（頭の骨の子の固定メッシュ DRIVER:NECK。複数マテリアルなら _SUBn）を、座った姿勢に合わせて曲げた形にする（k を書き換える）。
    首の部品は HIDE_OBJECT で隠すために頭の骨の固定メッシュにしてある（骨で動くメッシュは隠れない）。上体を寝かせて頭を起こすと、
    頭と一緒に動く首の下端が襟から離れる（2026-11-29、03b の姿勢で 24 mm -> 82 mm）。
    そこで、レストの首の頂点を高さで 0（下端）〜 1（上端）に分け、胸（RIG_Cest）と一緒に動かした位置と頭（RIG_Head）と一緒に動かした
    位置を、その割合で混ぜた座った姿勢の形にし、頭の骨のローカルに書き直す（下端は襟に、上端はヘルメットの中に付いたまま）。
    胸と頭の相対は座った姿勢と steer.ksanim の全コマで同じ（腕しか動かさない）なので、どのコマでも同じ形。AC が [HEAD_MOVEMENT] で
    首を回すときは頭と一緒に回る（YAW 5° まで）。法線・接線は胸と頭の回転を同じ割合で混ぜる。"""
    import driver_skeleton
    name = neck_name or driver_skeleton.NECK_MESH
    W0, W = fk(rest), fk(seated)
    head = next(n for n in walk_nodes(k.root) if n.name == HEAD)
    neck = next((c for c in head.children if c.name == name), None)
    if neck is None:
        return k
    parts = [neck] if neck.cls == 2 else [c for c in neck.children if c.cls == 2]
    M = np.eye(4) if neck.cls == 2 else np.array(neck.matrix, dtype=float).reshape(4, 4)
    recs = [np.frombuffer(p.vertices, "<f4").reshape(-1, 11).astype(float) for p in parts]
    P0 = [(np.c_[r[:, :3], np.ones(len(r))] @ M @ W0[HEAD])[:, :3] for r in recs]      # レストの世界
    lo, hi = min(p[:, 1].min() for p in P0), max(p[:, 1].max() for p in P0)
    to_cest = np.linalg.inv(W0[CEST]) @ W[CEST]
    to_head = np.linalg.inv(W0[HEAD]) @ W[HEAD]
    back = np.linalg.inv(M @ W[HEAD])
    for p, r, pw in zip(parts, recs, P0):
        t = np.clip((pw[:, 1] - lo) / max(hi - lo, 1e-9), 0.0, 1.0)[:, None]
        h = np.c_[pw, np.ones(len(pw))]
        pos_w = (1 - t) * (h @ to_cest)[:, :3] + t * (h @ to_head)[:, :3]
        rot_w = lambda v: ((1 - t) * (v @ M[:3, :3] @ W0[HEAD][:3, :3] @ to_cest[:3, :3])
                           + t * (v @ M[:3, :3] @ W0[HEAD][:3, :3] @ to_head[:3, :3]))
        out = r.copy()
        out[:, :3] = (np.c_[pos_w, np.ones(len(pos_w))] @ back)[:, :3]
        for a, b in ((3, 6), (8, 11)):
            v = rot_w(r[:, a:b]) @ back[:3, :3]
            out[:, a:b] = v / np.maximum(np.linalg.norm(v, axis=1, keepdims=True), 1e-12)
        p.vertices = out.astype("<f4").tobytes()
        c = out[:, :3].mean(0)
        p.bsphere = (float(c[0]), float(c[1]), float(c[2]), float(np.linalg.norm(out[:, :3] - c, axis=1).max()))
    return k


def walk_nodes(n):
    yield n
    for c in n.children:
        yield from walk_nodes(c)


def load_driver(kn5_path):
    """運転手の kn5 から solve_seated に渡す (レストの骨の相対行列, モデルの目のずれ eye_offset, 靴の爪先 toe_offsets)。"""
    import driver_eye
    import kn5io
    k = kn5io.read(str(kn5_path))
    rest = rest_from_kn5(kn5_path)
    return rest, driver_eye.eye_offset(k), toe_offsets(k, rest)


def load_cockpit(path=None):
    """取付点の辞書。path（JSON）が無ければ tools/cockpit_points.driver_cockpit()。"""
    if path:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    import cockpit_points
    return cockpit_points.driver_cockpit()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kn5", required=True)
    ap.add_argument("--cockpit", default=None, help="取付点の JSON（既定は tools/cockpit_points.py）")
    ap.add_argument("--out", required=True)
    ap.add_argument("--grip-deg", type=float, default=GRIP_DEG)
    a = ap.parse_args()
    rest, eye_local, toe = load_driver(a.kn5)
    rep = {}
    try:
        local = solve_seated(rest, load_cockpit(a.cockpit), eye_local, a.grip_deg, rep, toe=toe)
    except UnreachableError as e:
        sys.exit("driver_pose: " + str(e))
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    knhmod.write(to_knh(local), a.out)
    print("wrote", a.out, json.dumps(rep, default=float))


if __name__ == "__main__":
    main()
