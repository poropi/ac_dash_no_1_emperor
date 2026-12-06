"""車全体を一様に拡大したとき、運転手（1.70 m、拡大しない）が普通に座れる最小の倍率を求める調査。

    /opt/homebrew/bin/blender -b --python tools/scale_study.py -- [--json PATH] [--image PATH] [--no-render]

design/ の .blend は読むだけで保存しない（運転手の .blend を開き、外装と運転席を append して、メモリ上だけで測る）。
座標は Blender（+Y 前・+X 右・+Z 上・m）。原点は前後車軸の中点の真下の地面で、車は原点まわりに倍率 s で一様に拡大する。

拡大するもの（車の骨格）: 外装の全メッシュ（車輪・足まわりを含む）、運転席の .blend のうち車室の壁（Liner・Cage・Canopy・Bulkhead）と床（縞板）。
拡大しないもの（人の大きさのまま作り直す）: 運転手、座席・ハーネス、ハンドル（リム半径 0.1617 m）・コラム、ペダル、計器盤・スイッチ、
足元の囲い（toe box・heel plate・scuttle underside・front bulkhead）。これらは運転手に合わせて置き直す前提で、すき間の相手に入れない。

運転手の姿勢（角度ごとに 1 つ。s には依らない）:
  - 背もたれ = 骨盤の関節（RIG_Hips の頭）から首の付け根（RIG_Nek の頭）への線。RIG_Hips と RIG_Cest を同じだけ倒す（立ち姿の背骨の形のまま）。
  - 首は背もたれの半分だけ倒し、頭（RIG_Head）は立ち姿の向き（顔は前・水平）に戻す。
  - ハンドルの中心は左右の肩の関節からそれぞれ HUBS のどれか（倍率が最も小さくなるもの）、ハンドル面は肩の中点からハブへの線に垂直。
    ハブを肩から下げる角 β は、リムと太腿・膝・腹のすき間が RIM_THIGH_TARGET 以上で、いちばん低い位置（前が最もよく見える）を選ぶ。
    手首・指は運転席の作者の seated_pose.py と同じ式でリムの 9 時・3 時に合わせる（design/driver/scripts/grip_clearance.py を読み込んで使う）。
  - 足首の向き・ペダルの踏み面と靴底の関係は依頼 03c の着座と同じ。足首の床からの高さも 03c と同じ（heel plate の分を含む）。
    膝の内角（KNEES の中から、倍率が最も小さくなるもの）で足首の前後位置を決める。
  - 座る高さ: お尻の最も低い点と床（縞板の上面）の差を 03c と同じにする。
  - 腰の前後: 骨盤の関節の Y を SEAT_H_POINT.y × s + (03c の骨盤の関節と SEAT_H_POINT の差) とし、ΔY だけ前後に動かしてよい。
"""
import argparse
import json
import math
from pathlib import Path
import sys

sys.dont_write_bytecode = True  # design/ の下に __pycache__ を作らない

import bpy
import numpy as np
from mathutils import Matrix, Quaternion, Vector
from mathutils.bvhtree import BVHTree

ROOT = Path(__file__).resolve().parents[1]
DESIGN = ROOT / "design"
DRIVER_BLEND = DESIGN / "driver" / "dash_emperor_driver.blend"
COCKPIT_BLEND = DESIGN / "cockpit" / "dash_emperor_cockpit.blend"
EXTERIOR_BLEND = DESIGN / "exterior" / "dash_emperor_exterior.blend"
sys.path[:0] = [str(DESIGN / "driver" / "scripts"), str(DESIGN / "cockpit" / "scripts")]

RIG = "DRIVER:DRIVER"
HEAD_MESHES = ("DRIVER:HELMET", "DRIVER:VISOR")

# 今の車の大きさ（ユーザー指定・外装の実測）
SIZE = {"length": 2.80, "width": 1.55, "height": 1.40, "wheelbase": 1.75, "tyre_front": 0.63, "tyre_rear": 0.71}

# 条件（m）
HEAD_GAP = 0.020          # ヘルメット・バイザーと屋根・吸気・ケージ（3D の最短距離）
BODY_GAP = 0.015          # 脚・靴・腕・手袋・ペダル・リムと拡大した車
BACK_GAP = 0.040          # 胴（骨盤・胸）と後ろの隔壁・ケージ: 座席の背の殻の厚み（仮定）
SHOULDER_EXTRA = 0.15     # 肩の高さの内側の幅 >= 体の幅 + これ
ELBOW_SIDE_GAP = 0.075    # 肘の外側と側壁の間（片側。肩の 0.15 の半分にそろえた仮定）
LEG_HALF_WIDTH = 0.15     # ノーズの中の脚・ペダルは中心線から左右これ以内
NOSE_START_Y = 0.625      # その「ノーズの中」: 前の下アームの後ろの付け根（WishboneLO の y の最小）× s より前
RIM_THIGH_MIN = 0.015     # リムと太腿のすき間の条件
RIM_THIGH_TARGET = 0.025  # ハンドルの高さを決めるときの目標（条件 + 膝の動きの分 10 mm）
ROAD_LIMIT = 20.0         # リムの上を越えて見える最も近い路面がこれより近いこと（03c の視界検査と同じ 20 m）
HUBS = (0.45, 0.50, 0.55)  # 肩の関節からハブの中心の候補（依頼の 0.45〜0.55）。角度ごとに倍率が最も小さくなるものを選ぶ
ELBOW_MIN = 110.0         # 「肘を軽く曲げた」とみなす肘の内角の下限。これより曲がるハブの位置は使わない（0.45 m では 95° になる）
RIM_RADIUS = 0.1617
RIM_TUBE = 0.0144
KNEES = (115.0, 120.0, 125.0, 130.0, 135.0)  # 膝の内角の候補（自然な運転姿勢の範囲）。角度ごとに倍率が最も小さくなるものを選ぶ
NECK_SHARE = 0.5          # 首の付け根の骨を背もたれの何割倒すか


def KNEE_POLE(sign):
    """膝を向ける方向: 真上（股関節と足首を結ぶ鉛直面の中）。脚を中心線の左右 0.15 m に収めるため外へ開かない。"""
    return Vector((0.0, 0.0, 1.0))
ANGLES = (25.0, 30.0, 35.0, 40.0)
REC_THETA = 30.0          # 推奨の背もたれ（docs/progress/m3_scale_study.md の「推奨」）
REC_SCALE = 1.30          # 推奨の倍率（座面が 03c より 20 mm 高くなっても満たす値。--seat-offset 0.02 で 30° の最小は 1.286）

WINDOWS = {"Formed windscreen", "Canopy crown", "Quarter glazing -1", "Quarter glazing 1"}
FLOOR_PARTS = {"INTERIOR_PLACEHOLDER", "Footwell | aluminium pan", "Footwell | stamped treads"}
TUB_PREFIX = ("Liner |", "Cage |", "Canopy |", "Bulkhead |")
FRONT_SUSPENSION_SUFFIX = ("_LF", "_RF")


def category(name):
    if name.startswith(("Intake", "Scoop", "Remote air intake")):
        return "吸気"
    if name.startswith(("Main roll cage", "Chassis cross tubes", "Rear bay tubes", "Rear bulkhead diagonals",
                        "Wing stanchion", "Cage |")):
        return "ケージ"
    if name.startswith(("Canopy", "Rear roof seal", "Engine cowl", "Formed windscreen", "Windscreen", "Quarter",
                        "Cockpit sail", "Cowl return", "Engine cover")):
        return "屋根・風防"
    if name.endswith(FRONT_SUSPENSION_SUFFIX):
        return "前の足まわり"
    if name.endswith(("_LR", "_RR")):
        return "後ろの足まわり"
    return "その他"


def m2(v):
    """寸法を 0.01 m に四捨五入した文字列（2.135 → 2.14。報告の表と同じ丸め）。"""
    from decimal import Decimal, ROUND_HALF_UP
    return str(Decimal(str(round(float(v), 6))).quantize(Decimal("0.01"), rounding=ROUND_HALF_UP))


def r(v, n=4):
    if isinstance(v, (list, tuple, Vector, np.ndarray)):
        return [round(float(x), n) for x in v]
    return None if v is None else round(float(v), n)


def update():
    bpy.context.view_layer.update()


# ---------------------------------------------------------------- 読み込み

def append_objects(path, collection_name):
    with bpy.data.libraries.load(str(path), link=False) as (source, target):
        target.objects = list(source.objects)
    collection = bpy.data.collections.new(collection_name)
    bpy.context.scene.collection.children.link(collection)
    objects = []
    for obj in target.objects:
        if obj is None or obj.type not in {"MESH", "EMPTY"} or obj.get("photography_only"):
            continue
        collection.objects.link(obj)
        objects.append(obj)
    update()
    return collection, objects


def evaluated_mesh(obj, deps):
    ev = obj.evaluated_get(deps)
    mesh = ev.to_mesh()
    try:
        n = len(mesh.vertices)
        co = np.empty(n * 3)
        mesh.vertices.foreach_get("co", co)
        mesh.calc_loop_triangles()
        tri = np.empty(len(mesh.loop_triangles) * 3, dtype=np.int64)
        mesh.loop_triangles.foreach_get("vertices", tri)
    finally:
        ev.to_mesh_clear()
    m = np.array(ev.matrix_world)
    pts = co.reshape(-1, 3) @ m[:3, :3].T + m[:3, 3]
    return pts, tri.reshape(-1, 3)


class Structure:
    """拡大する車の骨格を s = 1 のまま 1 本の BVH にし、点を 1/s して問い合わせる（距離は ×s で実寸）。"""

    def __init__(self, objects):
        deps = bpy.context.evaluated_depsgraph_get()
        verts, tris, owner = [], [], []
        offset = 0
        self.names = []
        self.parts = {}
        for obj in objects:
            if obj.type != "MESH":
                continue
            pts, tri = evaluated_mesh(obj, deps)
            if not len(tri):
                continue
            k = len(self.names)
            self.names.append(obj.name)
            self.parts[obj.name] = pts
            verts.append(pts)
            tris.append(tri + offset)
            owner.append(np.full(len(tri), k))
            offset += len(pts)
        self.verts = np.concatenate(verts)
        self.tris = np.concatenate(tris)
        self.owner = np.concatenate(owner)
        self.bvh = BVHTree.FromPolygons(self.verts.tolist(), self.tris.tolist(), all_triangles=True)

    def name(self, index):
        return self.names[self.owner[index]]

    def any_within(self, points, gap, s):
        """points（実寸の世界座標）のどれかが gap 未満に近づいたら True。"""
        limit = gap / s
        find = self.bvh.find_nearest
        for p in points:
            if find(Vector(p / s), limit)[0] is not None:
                return True
        return False

    def nearest(self, points, s):
        best = (1e9, None, None)
        find = self.bvh.find_nearest
        for p in points:
            loc, _, idx, d = find(Vector(p / s))
            if loc is not None and d * s < best[0]:
                best = (d * s, self.name(idx), p)
        return best

    def cast(self, origin, direction, length, s, skip=()):
        """拡大した車の中で origin から direction へ length まで。当たった面を近い順に (距離, 名前)。"""
        o = Vector(origin) / s
        d = Vector(direction).normalized()
        remaining = length / s
        travelled = 0.0
        hits = []
        while remaining > 0 and len(hits) < 64:
            loc, _, idx, dist = self.bvh.ray_cast(o, d, remaining)
            if loc is None:
                break
            travelled += dist
            name = self.name(idx)
            if name not in skip:
                hits.append((travelled * s, name))
            o = loc + d * 1e-6
            travelled += 1e-6
            remaining -= dist + 1e-6
        return hits

    def first(self, origin, direction, length, s):
        h = self.cast(origin, direction, length, s)
        return h[0] if h else (None, None)


# ---------------------------------------------------------------- 1. 今の車室を測る

def measure_cabin(structure, exterior_names, cockpit_objects, baseline):
    out = {}
    by_name = {o.name: o for o in cockpit_objects}

    def top(name):
        o = by_name[name]
        return max((o.matrix_world @ Vector(c)).z for c in o.bound_box)

    floor = top("Footwell | stamped treads")
    out["floor_tread_top_z"] = r(floor)
    out["floor_pan_top_z"] = r(top("Footwell | aluminium pan"))
    out["heel_plate_top_z"] = r(top("Footwell | raised heel plate"))
    seat = by_name["SEAT_H_POINT"].matrix_world.translation
    out["seat_h_point"] = r(seat)
    out["driver_hip_empty"] = r(by_name["DRIVER_HIP"].matrix_world.translation)

    # 天井: 中心線から左右 0.12 m（ヘルメットの半幅）の 9 本の鉛直線で、z 0.60 より上の面を全部拾い、種類ごとに最も低い下面
    rows = []
    for y in np.arange(-0.70, 0.701, 0.02):
        lowest = {}
        for x in np.arange(-0.12, 0.1201, 0.03):
            for d, name in structure.cast((x, y, 0.60), (0, 0, 1), 1.0, 1.0):
                if name in WINDOWS or name in exterior_names or name.startswith(TUB_PREFIX):
                    c = category(name)
                    z = 0.60 + d
                    if c not in lowest or z < lowest[c][0]:
                        lowest[c] = (z, name)
        row = {"y": r(y, 3)}
        for c, (z, name) in lowest.items():
            row[c] = [r(z, 4), name]
        allz = [v[0] for v in lowest.values()]
        row["lowest"] = r(min(allz), 4) if allz else None
        row["headroom_above_floor"] = r(min(allz) - floor, 4) if allz else None
        rows.append(row)
    out["ceiling"] = rows

    # 内側の幅（肩・肘の高さ、03c の着座の値）: 中心線から左右へ水平に
    def width(y, z, s=1.0):
        left = structure.first((0, y, z), (-1, 0, 0), 2.0, s)
        right = structure.first((0, y, z), (1, 0, 0), 2.0, s)
        return left, right

    widths = []
    for label, z in (("shoulder", baseline["shoulder_z"]), ("elbow", baseline["elbow_z"])):
        for y in np.arange(-0.45, 0.451, 0.05):
            (dl, nl), (dr, nr) = width(y, z)
            widths.append({"level": label, "z": r(z, 3), "y": r(y, 3), "left": r(dl, 3), "left_part": nl,
                           "right": r(dr, 3), "right_part": nr,
                           "width": r(dl + dr, 3) if dl and dr else None})
    out["inner_width"] = widths

    # 足元: 前の足まわりの内側の端（|x| の最小）と、中心線・左右 0.15 m でのノーズの裏面、前デフの上面
    susp = [n for n in structure.parts if n.endswith(FRONT_SUSPENSION_SUFFIX)]
    nose = []
    for y in np.arange(0.55, 1.301, 0.05):
        inner = (9.0, None)
        for n in susp:
            p = structure.parts[n]
            band = p[(abs(p[:, 1] - y) < 0.025) & (p[:, 2] > 0.15)]
            if len(band):
                m = float(np.abs(band[:, 0]).min())
                if m < inner[0]:
                    inner = (m, n)
        row = {"y": r(y, 3), "suspension_inner_x": r(inner[0], 3) if inner[1] else None, "suspension_part": inner[1]}
        for x in (0.0, 0.15):
            d, name = structure.first((x, y, 0.42), (0, 0, 1), 1.0, 1.0)
            row[f"nose_underside_z_x{x:.2f}"] = r(0.42 + d, 3) if d is not None else None
            row[f"nose_underside_part_x{x:.2f}"] = name
            d, name = structure.first((x, y, 0.42), (0, 0, -1), 1.0, 1.0)
            row[f"below_z_x{x:.2f}"] = r(0.42 - d, 3) if d is not None else None
            row[f"below_part_x{x:.2f}"] = name
        nose.append(row)
    out["footwell"] = nose
    return out


# ---------------------------------------------------------------- 運転手の姿勢

def xrot(deg):
    return Quaternion((1, 0, 0), math.radians(deg))


class Poser:
    """seated_pose.py と同じ考え方（骨の世界での回転を指定し、二節の関節を解く）。位置のキーは打たない。"""

    def __init__(self, rig):
        self.rig = rig
        self.bones = rig.pose.bones
        self.basis = {p.name: p.matrix_basis.copy() for p in self.bones}
        self.location = rig.location.copy()

    def b(self, name):
        return self.bones["DRIVER:RIG_" + name]

    def reset(self):
        self.rig.location = self.location
        for p in self.bones:
            p.matrix_basis = self.basis[p.name]
        update()

    def point(self, name):
        return self.rig.matrix_world @ self.b(name).head

    def rotation(self, name):
        p = self.b(name)
        return p.matrix.to_quaternion() @ p.bone.matrix_local.to_quaternion().inverted()

    def turn(self, name, target):
        p = self.b(name)
        parent = p.parent
        inheritance = parent.matrix.to_quaternion() @ parent.bone.matrix_local.to_quaternion().inverted()
        rest = p.bone.matrix_local.to_quaternion()
        p.rotation_quaternion = rest.inverted() @ inheritance.inverted() @ target @ rest
        update()

    def link_pair(self, upper, lower, end, goal, pole, twist):
        p, q, e = self.point(upper), self.point(lower), self.point(end)
        a, b = (q - p).length, (e - q).length
        span = goal - p
        d = span.length
        u = span.normalized()
        if not abs(a - b) < d < a + b:
            raise ValueError(f"{upper}: 届かない（距離 {d:.4f} m、骨の長さ {a + b:.4f} m）")
        along = (d * d + a * a - b * b) / (2 * d)
        joint = p + along * u + (pole - u * pole.dot(u)).normalized() * math.sqrt(a * a - along * along)
        self.turn(upper, (q - p).rotation_difference(joint - p) @ self.rotation(upper))
        q, e = self.point(lower), self.point(end)
        self.turn(lower, (e - q).rotation_difference(goal - q) @ self.rotation(lower))
        self.turn(end, twist)

    def eye(self):
        head = self.b("Head")
        return self.rig.matrix_world @ head.matrix @ head.bone.matrix_local.inverted() @ Vector((0, .080, 1.574))

    def head_centre(self):
        head = self.b("Head")
        return self.rig.matrix_world @ head.matrix @ head.bone.matrix_local.inverted() @ Vector((0, .0095, 1.569))


def interior_angle(a, b, c):
    return math.degrees((a - b).angle(c - b))


def back_angle(poser):
    d = poser.point("Nek") - poser.point("Hips")
    return math.degrees(math.atan2(-d.y, d.z))


class DriverMeshes:
    def __init__(self, scene):
        self.body = scene.objects["DRIVER:BODY"]
        self.gloves = scene.objects["DRIVER:GLOVES"]
        self.head = [scene.objects[n] for n in HEAD_MESHES]
        groups = {g.index: g.name.replace("DRIVER:RIG_", "") for g in self.body.vertex_groups}
        dom = []
        for v in self.body.data.vertices:
            best = max(v.groups, key=lambda g: g.weight, default=None)
            dom.append(groups[best.group] if best else "")
        dom = np.array(dom)
        self.cls = {
            "torso": np.isin(dom, ["Hips", "Cest", "Clave_L", "Clave_R"]),
            "neck": np.isin(dom, ["Nek"]),
            "arms": np.isin(dom, ["Arm_L", "Arm_R", "ForeArm_L", "ForeArm_R"]),
            "legs": np.isin(dom, ["Leg_L", "Leg_R", "Shin_L", "Shin_R"]),
            "feet": np.isin(dom, ["Hill_L", "Hill_R", "Foot_L", "Foot_R"]),
        }
        self.dom = dom

    def capture(self):
        deps = bpy.context.evaluated_depsgraph_get()
        body, body_tri = evaluated_mesh(self.body, deps)
        gloves, _ = evaluated_mesh(self.gloves, deps)
        head = np.concatenate([evaluated_mesh(o, deps)[0] for o in self.head])
        return {"body": body, "body_tri": body_tri, "gloves": gloves, "head": head}


def buttock_bottom(cap, cls, hip):
    body = cap["body"]
    mask = (cls["torso"] | cls["legs"]) & (np.linalg.norm(body - np.array(hip), axis=1) < 0.30)
    return float(body[mask][:, 2].min())


def thigh_bvh(cap, cls):
    """太腿・膝・すね・腹（腕と手を除く体）の BVH。"""
    keep = cls["torso"] | cls["legs"] | cls["neck"]
    tri = cap["body_tri"]
    tri = tri[keep[tri].all(axis=1)]
    return BVHTree.FromPolygons(cap["body"].tolist(), tri.tolist(), all_triangles=True)


def rim_points(hub, axis, step=2, tube=12):
    x = Vector((1, 0, 0))
    u = x.cross(axis).normalized()
    pts = []
    for t in range(0, 360, step):
        c, sn = math.cos(math.radians(t)), math.sin(math.radians(t))
        for k in range(tube):
            ph = 2 * math.pi * k / tube
            radial = RIM_RADIUS + RIM_TUBE * math.cos(ph)
            pts.append(hub + radial * (c * x + sn * u) + RIM_TUBE * math.sin(ph) * axis)
    return pts


def rim_top_elevation(hub, axis, eye):
    """目からリムの 12 時の管の上の縁へ接する線の仰角（度、下向きが負）。"""
    x = Vector((1, 0, 0))
    u = x.cross(axis).normalized()
    best = -90.0
    for k in range(72):
        ph = 2 * math.pi * k / 72
        p = hub + (RIM_RADIUS + RIM_TUBE * math.cos(ph)) * u + RIM_TUBE * math.sin(ph) * axis
        d = p - eye
        best = max(best, math.degrees(math.atan2(d.z, d.y)))
    return best


def glove_envelope(gloves, hub, axis, bin_size=0.005, step=5):
    """手袋の頂点を、ハブの軸のまわりの (軸方向の位置, 半径) に直し、軸方向 5 mm ごとの最大半径の円を 5° ごとに並べる。
    手はリムを握ったまま一緒に回るとみなすので、±270° 回したときに手袋が通る外側の面になる。"""
    a = np.array(axis)
    rel = gloves - np.array(hub)
    h = rel @ a
    radial = rel - np.outer(h, a)
    rho = np.linalg.norm(radial, axis=1)
    x = np.array([1.0, 0.0, 0.0])
    u = np.cross(x, a)
    u /= np.linalg.norm(u)
    pts = []
    bins = np.floor(h / bin_size).astype(int)
    for b in np.unique(bins):
        m = bins == b
        r_max = rho[m].max()
        hh = h[m].mean()
        for k in range(0, 360, step):
            c, sn = math.cos(math.radians(k)), math.sin(math.radians(k))
            pts.append(np.array(hub) + hh * a + r_max * (c * x + sn * u))
    return np.array(pts)


def min_distance(bvh, points):
    best = (1e9, None)
    for p in points:
        loc, _, _, d = bvh.find_nearest(p)
        if loc is not None and d < best[0]:
            best = (d, p)
    return best


class Study:
    def __init__(self, scene, poser, meshes, frame2, baseline, pedal_faces):
        self.scene, self.poser, self.meshes = scene, poser, meshes
        self.frame2 = frame2
        self.base = baseline
        self.pedal_faces = pedal_faces

    def pose_arms(self, beta, hub_dist):
        P = self.poser
        left, right = P.point("Arm_L"), P.point("Arm_R")
        mid = (left + right) / 2
        half = (right - left).length / 2
        axis = Vector((0, math.cos(math.radians(beta)), -math.sin(math.radians(beta))))
        hub = mid + math.sqrt(hub_dist ** 2 - half ** 2) * axis
        f2 = self.frame2
        adjust = f2["old_axis"].rotation_difference(axis)
        for side, sign in (("L", -1), ("R", 1)):
            hand, hand_rotation = f2["hand"][side], f2["hand_rot"][side]
            grip = Vector((sign * RIM_RADIUS, 0, 0))
            tangent = Vector((0, -axis.z, axis.y))
            wrap = Quaternion(tangent, math.radians(sign * 25))
            goal = hub + grip + wrap @ (adjust @ (hand - f2["base"] + f2["old_center"] - f2["old_hub"]) - grip)
            P.link_pair("Arm_" + side, "ForeArm_" + side, "HAND_" + side, goal,
                        Vector((sign * .01, -.18, -1.0)), wrap @ adjust @ hand_rotation)
        from grip_clearance import adjust_grip
        adjust_grip(self.poser.rig, hub, axis)
        return hub, axis

    def pose_legs(self, hip_above_floor, knee):
        P = self.poser
        f2 = self.frame2
        knees = {}
        for side, sign in (("L", -1), ("R", 1)):
            leg = P.point("Leg_" + side)
            a = (P.point("Shin_" + side) - leg).length
            b = (P.point("Hill_" + side) - P.point("Shin_" + side)).length
            d = math.sqrt(a * a + b * b - 2 * a * b * math.cos(math.radians(knee)))
            hip = P.point("Hips")
            az = hip.z - hip_above_floor + self.base["ankle_above_floor"][side]
            ax = self.base["ankle_x"][side]
            ay = leg.y + math.sqrt(d * d - (ax - leg.x) ** 2 - (az - leg.z) ** 2)
            P.link_pair("Leg_" + side, "Shin_" + side, "Hill_" + side, Vector((ax, ay, az)),
                        KNEE_POLE(sign), f2["ankle_rot"][side])
            knees[side] = interior_angle(P.point("Leg_" + side), P.point("Shin_" + side), P.point("Hill_" + side))
        return knees

    def pedal_points(self):
        P = self.poser
        pts = []
        pads = {}
        for side, sign, face in (("L", -1, self.pedal_faces[0]), ("R", 1, self.pedal_faces[2])):
            ankle = P.point("Hill_" + side)
            rot = P.rotation("Hill_" + side)
            rest_hill = P.b("Hill_" + side).bone.head_local
            pad = ankle + rot @ (Vector((sign * .119, .100, 0)) - rest_hill)
            pads[side] = pad
        pads["B"] = (pads["L"] + pads["R"]) / 2
        orient = Quaternion((1, 0, 0), math.radians(9))
        across, up = orient @ Vector((1, 0, 0)), orient @ Vector((0, 1, 0))
        for key, (w, h) in (("L", (.050, .078)), ("B", (.052, .067)), ("R", (.043, .105))):
            c = pads[key]
            for i in (-1, 1):
                for j in (-1, 1):
                    pts.append(c + across * i * w / 2 + up * j * h / 2 - Vector((0, 0, .004)))
            pivot = c + up * .060
            pts += [pivot, pivot - Vector((0, 0, .04)), pivot + across * .02, pivot - across * .02]
        return np.array([list(p) for p in pts]), {k: r(v) for k, v in pads.items()}

    def pose(self, theta, knee, hub_dist):
        """背もたれ theta・膝の内角 knee の姿勢を作り、s に依らない量と、位置決め前の点群を返す。"""
        P = self.poser
        P.reset()
        P.turn("Hips", xrot(theta))
        P.turn("Cest", xrot(theta))
        P.turn("Nek", xrot(theta * NECK_SHARE))
        P.turn("Head", Quaternion())
        hip = P.point("Hips")
        # 足 → お尻の高さ → 足をもう一度（お尻の形が脚の向きで少し変わるため）
        hip_above = self.base["hip_above_floor"]
        for _ in range(3):
            knees = self.pose_legs(hip_above, knee)
            cap = self.meshes.capture()
            bottom = buttock_bottom(cap, self.meshes.cls, hip)
            hip_above = self.base["buttock_gap"] + (hip.z - bottom)
        # ハンドルの高さ: リムと太腿・膝・腹のすき間が目標以上でいちばん低い位置
        hub, axis = self.pose_arms(20.0, hub_dist)
        cap = self.meshes.capture()
        tb = thigh_bvh(cap, self.meshes.cls)
        shoulder_mid = (P.point("Arm_L") + P.point("Arm_R")) / 2
        half = (P.point("Arm_R") - P.point("Arm_L")).length / 2
        scan = []
        chosen = None
        for beta in np.arange(-15.0, 60.01, 0.5):
            ax = Vector((0, math.cos(math.radians(beta)), -math.sin(math.radians(beta))))
            h = shoulder_mid + math.sqrt(hub_dist ** 2 - half ** 2) * ax
            gap, _ = min_distance(tb, rim_points(h, ax, step=4, tube=8))
            scan.append((float(beta), gap))
            if gap >= RIM_THIGH_TARGET:
                chosen = float(beta)
        if chosen is None:
            chosen = max(scan, key=lambda t: t[1])[0]
        hub, axis = self.pose_arms(chosen, hub_dist)
        cap = self.meshes.capture()
        tb = thigh_bvh(cap, self.meshes.cls)
        rim = rim_points(hub, axis)
        rim_gap, rim_near = min_distance(tb, rim)
        near_vertex = int(np.argmin(np.linalg.norm(cap["body"] - np.array(rim_near), axis=1)))
        eye = P.eye()
        cls = self.meshes.cls
        body = cap["body"]
        sh = {s: P.point("Arm_" + s) for s in "LR"}
        el = {s: P.point("ForeArm_" + s) for s in "LR"}
        wr = {s: P.point("HAND_" + s) for s in "LR"}
        z_sh = (sh["L"].z + sh["R"].z) / 2
        y_sh = (sh["L"].y + sh["R"].y) / 2
        slab = body[(abs(body[:, 2] - z_sh) < 0.03) & (abs(body[:, 1] - y_sh) < 0.15)]
        body_width = float(slab[:, 0].max() - slab[:, 0].min())
        arm_pts = np.concatenate([body[cls["arms"]], cap["gloves"]])
        elbow_out = {}
        for s, sign in (("L", -1), ("R", 1)):
            near = arm_pts[np.linalg.norm(arm_pts - np.array(el[s]), axis=1) < 0.07]
            elbow_out[s] = float((near[:, 0] * sign).max())
        pedals, pads = self.pedal_points()
        hip = P.point("Hips")
        pose = {
            "theta": theta, "knee": knee, "hub_dist": hub_dist,
            "back_angle": back_angle(P),
            "hip": hip.copy(), "hip_above_floor": hip_above, "buttock_bottom": bottom,
            "eye": eye.copy(), "head_centre": P.head_centre().copy(),
            "hub": hub.copy(), "axis": axis.copy(), "beta": chosen, "beta_scan": scan,
            "rim_thigh_gap": rim_gap, "rim_thigh_part": self.meshes.dom[near_vertex],
            "rim_top_elevation": rim_top_elevation(hub, axis, eye),
            "shoulder_to_hub": {s: (hub - sh[s]).length for s in "LR"},
            "elbow_interior": {s: interior_angle(sh[s], el[s], wr[s]) for s in "LR"},
            "knee_interior": {s: interior_angle(P.point("Leg_" + s), P.point("Shin_" + s), P.point("Hill_" + s))
                              for s in "LR"},
            "shoulder": {s: sh[s].copy() for s in "LR"}, "elbow": {s: el[s].copy() for s in "LR"},
            "shoulder_z": z_sh, "shoulder_y": y_sh, "body_width": body_width, "elbow_out": elbow_out,
            "helmet_top": float(cap["head"][:, 2].max()),
            "pads": pads,
            # 点群（位置決め前）
            "P_head": cap["head"],
            "P_torso": body[cls["torso"]],
            "P_arms": np.concatenate([body[cls["arms"]], cap["gloves"][::3]]),
            "P_legs": body[cls["legs"]],
            "P_feet": body[cls["feet"]],
            "P_pedals": pedals,
            # リムと、±270° 回したときに手袋が通る外側の包み（ハブの軸のまわりの回転体）
            "P_rim": np.concatenate([np.array([list(p) for p in rim_points(hub, axis, step=3, tube=6)]),
                                     glove_envelope(cap["gloves"], hub, axis)]),
            "P_all_body": body,
            "P_gloves": cap["gloves"],
        }
        return pose


# ---------------------------------------------------------------- 拡大した車との照合

class Fit:
    def __init__(self, structure, pose, seat_y, hip_seat_dy, floor_z, leg_structure=None):
        self.st = structure
        self.leg_st = leg_structure or structure
        self.pose = pose
        self.seat_y, self.hip_seat_dy, self.floor_z = seat_y, hip_seat_dy, floor_z
        rng = np.random.default_rng(0)
        head = pose["P_head"]
        self.ray_samples = head[rng.choice(len(head), size=min(80, len(head)), replace=False)]

    def offset(self, s, dy):
        hip = self.pose["hip"]
        return np.array([0.0, self.seat_y * s + self.hip_seat_dy + dy - hip.y,
                         self.floor_z * s + self.pose["hip_above_floor"] - hip.z])

    def ok(self, s, dy, names=None):
        """全部を満たすか（外れた所で打ち切る）。"""
        for c in names or CONSTRAINTS:
            if not self.check(s, dy, (c,))[c]:
                return False
        return True

    def check(self, s, dy, names=None):
        """条件ごとの合否（True = 満たす）。"""
        T = self.offset(s, dy)
        p = self.pose
        st = self.st
        res = {}
        want = names or CONSTRAINTS
        if "head" in want:
            ok = not st.any_within(p["P_head"] + T, HEAD_GAP, s)
            if ok:
                c = Vector(p["head_centre"]) + Vector(T)
                for v in self.ray_samples + T:
                    d = Vector(v) - c
                    if st.cast(c, d, d.length, s):
                        ok = False
                        break
            res["head"] = ok
        if "back" in want:
            res["back"] = not st.any_within(p["P_torso"] + T, BACK_GAP, s)
        if "width" in want:
            res["width"] = self.width_margin(s, T)[0] >= 0 and min(self.elbow_gaps(s, T).values()) >= ELBOW_SIDE_GAP
        if "legs" in want:
            pts = np.concatenate([p["P_legs"], p["P_feet"]]) + T
            nose = pts[pts[:, 1] >= NOSE_START_Y * s]
            res["legs"] = (not self.leg_st.any_within(pts, BODY_GAP, s)) and (not len(nose) or np.abs(nose[:, 0]).max() <= LEG_HALF_WIDTH)
        if "pedals" in want:
            pts = p["P_pedals"] + T
            res["pedals"] = (not self.leg_st.any_within(pts, BODY_GAP, s)) and np.abs(pts[:, 0]).max() <= LEG_HALF_WIDTH
        if "arms" in want:
            res["arms"] = not st.any_within(p["P_arms"] + T, BODY_GAP, s)
        if "rim" in want:
            res["rim"] = not st.any_within(p["P_rim"] + T, BODY_GAP, s)
        return res

    def width_margin(self, s, T):
        z = self.pose["shoulder_z"] + T[2]
        y0 = self.pose["shoulder_y"] + T[1]
        worst = (9.0, None)
        for y in (y0 - 0.10, y0, y0 + 0.10):
            dl, nl = self.st.first((0, y, z), (-1, 0, 0), 3.0, s)
            dr, nr = self.st.first((0, y, z), (1, 0, 0), 3.0, s)
            w = (dl or 9) + (dr or 9)
            if w < worst[0]:
                worst = (w, (nl, nr))
        return worst[0] - self.pose["body_width"] - SHOULDER_EXTRA, worst

    def elbow_gaps(self, s, T):
        gaps = {}
        for side, sign in (("L", -1), ("R", 1)):
            e = self.pose["elbow"][side] + Vector(T)
            d, _ = self.st.first((0, e.y, e.z), (sign, 0, 0), 3.0, s)
            gaps[side] = (d or 9) - self.pose["elbow_out"][side]
        return gaps

    def glove_sweep(self, s, dy, step=5):
        """ハンドルを ±270° 回したとき、リムを握った手袋（リムと一緒に回るとみなす）と拡大した車の最短距離。"""
        T = Vector(self.offset(s, dy))
        hub = self.pose["hub"] + T
        axis = self.pose["axis"]
        gloves = [Vector(v) + T for v in self.pose["P_gloves"][::2]]
        best = (9.0, None, None)
        for a in range(-270, 271, step):
            rot = Matrix.Rotation(math.radians(a), 3, axis)
            pts = np.array([list(hub + rot @ (v - hub)) for v in gloves])
            d, name, _ = self.st.nearest(pts, s)
            if d < best[0]:
                best = (d, name, a)
        return {"min_mm": best[0] * 1000, "nearest": best[1], "at_deg": best[2]}

    def view(self, s, dy, quick=False):
        """目の水平の視線が風防だけを通るか、リムの上を越えて見える最も近い路面までの水平距離。"""
        T = Vector(self.offset(s, dy))
        eye = self.pose["eye"] + T
        horiz = self.st.cast(eye, (0, 1, 0), 3.0 * s, s)
        horizontal_ok = bool(horiz) and all(n in WINDOWS for _, n in horiz) and any(n == "Formed windscreen" for _, n in horiz)
        a_rim = self.pose["rim_top_elevation"]
        rim_road = eye.z / math.tan(math.radians(-a_rim)) if a_rim < 0 else None
        visible = None
        blocker = None
        a = a_rim + 0.05
        a_stop = -math.degrees(math.atan2(eye.z, ROAD_LIMIT)) if quick else -0.2
        while a < a_stop:
            d = Vector((0, math.cos(math.radians(a)), math.sin(math.radians(a))))
            length = eye.z / math.sin(math.radians(-a))
            hits = self.st.cast(eye, d, length, s)
            opaque = [h for h in hits if h[1] not in WINDOWS]
            if not opaque and any(n == "Formed windscreen" for _, n in hits):
                visible = eye.z / math.tan(math.radians(-a))
                break
            if blocker is None and opaque:
                blocker = opaque[0][1]
            a += 0.05
        return {"horizontal_through_windscreen": horizontal_ok,
                "horizontal_hits": [(r(dd, 3), n) for dd, n in horiz[:4]],
                "eye_z": eye.z, "rim_line_road_m": rim_road, "nearest_visible_road_m": visible,
                "first_blocker_below": blocker,
                "ok": horizontal_ok and visible is not None and visible <= ROAD_LIMIT}

    def report(self, s, dy):
        T = self.offset(s, dy)
        p, st = self.pose, self.st
        head = st.nearest(p["P_head"] + T, s)
        legs = st.nearest(np.concatenate([p["P_legs"], p["P_feet"]]) + T, s)
        fs = [n for n in st.names if n.endswith(FRONT_SUSPENSION_SUFFIX)]
        pts = np.concatenate([p["P_legs"], p["P_feet"], p["P_pedals"]]) + T
        sub = SubStructure(st, fs)
        susp = sub.nearest(pts, s)
        back = st.nearest(p["P_torso"] + T, s)
        arms = st.nearest(p["P_arms"] + T, s)
        rim = st.nearest(p["P_rim"] + T, s)
        ped = st.nearest(p["P_pedals"] + T, s)
        wm, (w, parts) = self.width_margin(s, T)
        legs_all = np.concatenate([p["P_legs"], p["P_feet"]]) + T
        nose = legs_all[legs_all[:, 1] >= NOSE_START_Y * s]
        return {
            "head_gap_mm": head[0] * 1000, "head_nearest": head[1], "head_nearest_kind": category(head[1]),
            "helmet_top_z": p["helmet_top"] + T[2],
            "back_gap_mm": back[0] * 1000, "back_nearest": back[1],
            "arms_gap_mm": arms[0] * 1000, "arms_nearest": arms[1],
            "legs_gap_mm": legs[0] * 1000, "legs_nearest": legs[1],
            "front_suspension_gap_mm": susp[0] * 1000, "front_suspension_nearest": susp[1],
            "pedals_gap_mm": ped[0] * 1000, "pedals_nearest": ped[1],
            "legs_max_abs_x_in_nose": float(np.abs(nose[:, 0]).max()) if len(nose) else None,
            "pedals_max_abs_x": float(np.abs(p["P_pedals"][:, 0]).max()),
            "rim_to_car_mm": rim[0] * 1000, "rim_nearest": rim[1],
            "shoulder_inner_width": w, "shoulder_width_parts": parts, "body_width": p["body_width"],
            "shoulder_margin_mm": wm * 1000,
            "elbow_side_gap_mm": {k: v * 1000 for k, v in self.elbow_gaps(s, T).items()},
            "hip": list(Vector(p["hip"]) + Vector(T)), "eye": list(Vector(p["eye"]) + Vector(T)),
            "hub": list(Vector(p["hub"]) + Vector(T)),
            "floor_z": self.floor_z * s,
        }


class SubStructure(Structure):
    def __init__(self, parent, names):
        verts, tris, owner = [], [], []
        offset = 0
        self.names = []
        self.parts = {}
        for n in names:
            pts = parent.parts[n]
            k = parent.names.index(n)
            tri = parent.tris[parent.owner == k]
            # 親の通し番号から部品内の番号へ
            base = sum(len(parent.parts[m]) for m in parent.names[:k])
            self.names.append(n)
            verts.append(pts)
            tris.append(tri - base + offset)
            owner.append(np.full(len(tri), len(self.names) - 1))
            offset += len(pts)
        self.verts = np.concatenate(verts)
        self.tris = np.concatenate(tris)
        self.owner = np.concatenate(owner)
        self.bvh = BVHTree.FromPolygons(self.verts.tolist(), self.tris.tolist(), all_triangles=True)


CONSTRAINTS = ("head", "back", "width", "legs", "pedals", "arms", "rim")
LABEL = {"head": "ヘルメットの上（屋根・吸気・ケージ）", "back": "背中と後ろの隔壁（座席の殻 40 mm）",
         "width": "肩・肘の左右の余裕", "legs": "脚とノーズ・前の足まわり",
         "pedals": "ペダルとノーズ", "arms": "腕・手と車体", "rim": "リム・握った手袋（±270°）と車体（風防・ケージ）",
         "view": "目の高さと前方の視界"}


def search(fit, lo=1.0, hi=2.2):
    """条件ごとの最小倍率と、全部を同時に満たす最小倍率（腰の前後 ΔY を動かしてよい）。"""
    dys = np.round(np.arange(-0.30, 0.3001, 0.02), 3)
    ss = np.round(np.arange(lo, hi + 1e-9, 0.02), 3)
    each = {c: None for c in CONSTRAINTS}
    combined = None
    for s in ss:
        for dy in dys:
            res = fit.check(s, dy)
            for c in CONSTRAINTS:
                if res[c] and each[c] is None:
                    each[c] = s
            if all(res.values()) and combined is None:
                combined = s
        if combined is not None and all(v is not None for v in each.values()):
            break

    def refine(names, s_coarse):
        if s_coarse is None:
            return None, []
        best = None
        for s in np.round(np.arange(max(lo, s_coarse - 0.02), s_coarse + 1e-9, 0.002), 4):
            ok = [dy for dy in np.round(np.arange(-0.30, 0.3001, 0.005), 4) if fit.ok(s, dy, names)]
            if ok:
                best = (float(s), ok)
                break
        return best if best else (float(s_coarse), [])

    out = {"each": {}, "combined": None}
    for c in CONSTRAINTS:
        s_c, dys_c = refine((c,), each[c])
        out["each"][c] = {"s": s_c, "dy_range": [min(dys_c), max(dys_c)] if dys_c else None}
    s_all, dys_all = refine(CONSTRAINTS, combined)
    if s_all is not None:
        # ΔY が取れる範囲の中央（両端で条件がぎりぎり）
        dy_mid = float(np.round(dys_all[len(dys_all) // 2], 4))
        below = round(s_all - 0.002, 4)
        failing = {}
        for dy in np.round(np.arange(-0.30, 0.3001, 0.01), 3):
            for c, ok in fit.check(below, dy).items():
                if not ok:
                    failing[c] = failing.get(c, 0) + 1
        # 決め手: s_all のすぐ下で、条件ごとに満たせる ΔY の範囲（どれも重ならないので s がここで決まる）
        passing = {}
        for c in CONSTRAINTS:
            ok = [float(dy) for dy in np.round(np.arange(-0.30, 0.3001, 0.005), 4) if fit.check(below, dy, (c,))[c]]
            passing[c] = intervals(ok, 0.005)
        out["combined"] = {"s": s_all, "dy_range": [min(dys_all), max(dys_all)], "dy": dy_mid,
                           "failing_just_below": failing, "pass_ranges_just_below": passing, "below": below}
    return out


def intervals(values, step):
    out = []
    for v in values:
        if out and abs(v - out[-1][1] - step) < 1e-6:
            out[-1][1] = v
        else:
            out.append([v, v])
    return out


def view_search(fit, s_from, lo_dy=-0.30, hi_dy=0.30):
    """視界まで含めて全部を満たす最小の倍率（s_from から上へ）。"""
    for s in np.round(np.arange(s_from, 2.6, 0.01), 3):
        for dy in np.round(np.arange(lo_dy, hi_dy + 1e-9, 0.02), 3):
            if fit.ok(s, dy) and fit.view(s, dy, quick=True)["ok"]:
                return float(s), float(dy)
    return None, None


# ---------------------------------------------------------------- 絵

def bake(obj_names, name, offset, collection):
    deps = bpy.context.evaluated_depsgraph_get()
    out = []
    for n in obj_names:
        obj = bpy.data.objects[n]
        ev = obj.evaluated_get(deps)
        mesh = bpy.data.meshes.new_from_object(ev)
        mesh.transform(ev.matrix_world)
        mesh.transform(Matrix.Translation(offset))
        o = bpy.data.objects.new(f"{name}:{n}", mesh)
        collection.objects.link(o)
        out.append(o)
    return out


def text(collection, body, location, size, color, font, align="CENTER"):
    curve = bpy.data.curves.new("label", "FONT")
    curve.body = body
    curve.size = size
    curve.align_x = align
    if font:
        curve.font = font
    o = bpy.data.objects.new("label", curve)
    # 本文の +X を画面の右（−Y）、+Y を上（+Z）、表を −X（カメラ側）へ
    o.matrix_world = Matrix.Translation(location) @ Matrix(((0, 0, -1, 0), (-1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 0, 1)))
    o.color = color
    collection.objects.link(o)
    return o


def box(collection, name, lo, hi, color):
    import bmesh
    mesh = bpy.data.meshes.new(name)
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bm.to_mesh(mesh)
    bm.free()
    o = bpy.data.objects.new(name, mesh)
    lo, hi = Vector(lo), Vector(hi)
    o.location = (lo + hi) / 2
    o.scale = hi - lo
    o.color = color
    collection.objects.link(o)
    return o


def render_side(scene, exterior_collection, s_rec, theta_rec, rec_fit, rec_dy, baseline_objs, image_path, info):
    pic = bpy.data.collections.new("picture")
    scene.collection.children.link(pic)
    # 外装の本体はシーンから外し、インスタンスで 2 台（今の大きさと拡大）を並べる
    scene.collection.children.unlink(exterior_collection)
    for c in list(scene.collection.children):
        if c.name.startswith("Cockpit"):
            scene.collection.children.unlink(c)
    for o in scene.objects:
        if o.name.startswith("DRIVER:"):
            o.hide_render = True
    glass = (0.78, 0.84, 0.90, 1)
    body_col = (0.50, 0.53, 0.57, 1)
    tyre_col = (0.30, 0.31, 0.33, 1)
    for o in exterior_collection.all_objects:
        if o.type != "MESH":
            continue
        if o.name in WINDOWS:
            o.color = glass
        elif o.name.startswith(("TyreCarcass", "TreadBlocks")):
            o.color = tyre_col
        else:
            o.color = body_col
    gap = 1.2
    new_y = 0.0                                   # 拡大した車の原点（画面の右。+Y は画面の左）
    cur_y = new_y + 1.55 * s_rec + gap + 1.25     # 今の車の原点（その左）
    # 外装の各メッシュを 2 台分複製し、親・拘束を外して世界の行列を焼く（今の大きさと、原点まわりに s 倍）
    originals = [(o, o.matrix_world.copy()) for o in exterior_collection.all_objects if o.type == "MESH"]
    for y, sc in ((cur_y, 1.0), (new_y, s_rec)):
        M = Matrix.Translation((0, y, 0)) @ Matrix.Scale(sc, 4)
        for o, mw in originals:
            c = o.copy()
            c.parent = None
            c.constraints.clear()
            c.animation_data_clear()
            pic.objects.link(c)
            c.matrix_world = M @ mw
    driver_col = (0.93, 0.36, 0.08, 1)
    # 運転手は車の手前（カメラ側 −X）へ 2 m ずらして重ねる（正投影なので大きさ・位置は変わらない）
    for o in baseline_objs:
        o.location = (-2.0, cur_y, 0)
        o.color = driver_col
    for o in rec_fit:
        o.location = (-2.0, new_y, 0)
        o.color = driver_col
    font = None
    for path in ("/System/Library/Fonts/ヒラギノ角ゴシック W6.ttc", "/Library/Fonts/Arial Unicode.ttf"):
        try:
            font = bpy.data.fonts.load(path)
            break
        except Exception:
            pass
    ink = (0.10, 0.10, 0.12, 1)
    ground_lo = new_y - 1.25 * s_rec - 0.4
    ground_hi = cur_y + 1.55 + 0.4
    box(pic, "ground", (-3.0, ground_lo, -0.03), (-2.9, ground_hi, 0.0), ink)
    # 1 m の物差し
    x0 = ground_lo + 0.25
    box(pic, "scale bar", (-3.0, x0, -0.16), (-2.9, x0 + 1.0, -0.13), ink)
    for k in range(0, 11):
        h = 0.05 if k % 5 else 0.09
        box(pic, "tick", (-3.0, x0 + k * 0.1 - 0.004, -0.13), (-2.9, x0 + k * 0.1 + 0.004, -0.13 + h), ink)
    text(pic, "1 m", Vector((-3.2, x0 + 0.5, -0.38)), 0.16, ink, font)
    top = max(1.40 * s_rec, 1.40) + 0.30
    text(pic, info["current_title"], Vector((-3.2, cur_y, top + 0.18)), 0.17, ink, font)
    text(pic, info["current_sub"], Vector((-3.2, cur_y, top - 0.06)), 0.12, ink, font)
    text(pic, info["scaled_title"], Vector((-3.2, new_y, top + 0.18)), 0.17, ink, font)
    text(pic, info["scaled_sub"], Vector((-3.2, new_y, top - 0.06)), 0.12, ink, font)
    text(pic, info["footer"], Vector((-3.2, (ground_lo + ground_hi) / 2, -0.62)), 0.11, ink, font)
    # カメラ
    cam_data = bpy.data.cameras.new("side")
    cam_data.type = "ORTHO"
    cam = bpy.data.objects.new("side", cam_data)
    pic.objects.link(cam)
    width = ground_hi - ground_lo + 0.2
    zmin, zmax = -0.85, top + 0.45
    height = zmax - zmin
    res_x = 1600
    res_y = int(round(res_x * height / width / 2) * 2)
    cam_data.ortho_scale = width
    cam.location = (-20, (ground_lo + ground_hi) / 2, (zmin + zmax) / 2)
    cam.rotation_euler = Vector((1, 0, 0)).to_track_quat("-Z", "Y").to_euler()
    cam_data.clip_end = 50
    scene.camera = cam
    scene.render.engine = "BLENDER_WORKBENCH"
    sh = scene.display.shading
    sh.light = "FLAT"
    sh.color_type = "OBJECT"
    sh.show_shadows = False
    sh.show_cavity = False
    sh.show_object_outline = False
    if scene.world is None:
        scene.world = bpy.data.worlds.new("white")
    scene.world.color = (1, 1, 1)
    scene.view_settings.view_transform = "Standard"
    scene.view_settings.look = "None"
    scene.render.film_transparent = False
    scene.render.resolution_x, scene.render.resolution_y = res_x, res_y
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "JPEG"
    scene.render.image_settings.quality = 90
    scene.render.filepath = str(image_path)
    bpy.ops.render.render(write_still=True)
    return res_x, res_y


# ---------------------------------------------------------------- 本体

def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", default=str(ROOT / "export" / "scale_study" / "scale_study.json"))
    ap.add_argument("--image", default=str(ROOT / "docs" / "progress" / "m3_scale_study_side.jpg"))
    ap.add_argument("--no-render", action="store_true")
    ap.add_argument("--angles", default=",".join(str(a) for a in ANGLES))
    ap.add_argument("--recommend", type=float, default=REC_THETA, help="絵に使う背もたれの角度")
    ap.add_argument("--scale", type=float, default=REC_SCALE, help="絵に使う倍率")
    ap.add_argument("--seat-offset", type=float, default=0.0, help="感度: お尻と床の差を 03c よりこれだけ大きくする（m）")
    args = ap.parse_args(argv)
    angles = [float(a) for a in args.angles.split(",")]

    bpy.ops.wm.open_mainfile(filepath=str(DRIVER_BLEND))
    scene = bpy.context.scene
    scene.frame_set(2)
    rig = scene.objects[RIG]
    exterior_collection, exterior = append_objects(EXTERIOR_BLEND, "Exterior")
    cockpit_collection, cockpit = append_objects(COCKPIT_BLEND, "Cockpit")
    exterior_names = {o.name for o in exterior}
    cp = {o.name: o for o in cockpit}
    meshes = DriverMeshes(scene)

    # フレーム 2 の手・足首（seated_pose.py と同じ基準）
    poser = Poser(rig)
    f2 = {"hand": {s: poser.point("HAND_" + s) for s in "LR"},
          "hand_rot": {s: poser.rotation("HAND_" + s) for s in "LR"},
          "ankle_rot": {s: poser.rotation("Hill_" + s) for s in "LR"},
          "base": poser.point("Center"),
          "old_center": Vector((0, .17615, .39899)), "old_hub": Vector((0, .235, .655)),
          "old_axis": Vector((0, .915, -.403)).normalized()}

    structure_objs = [o for o in exterior if o.type == "MESH" and o.name not in FLOOR_PARTS] + \
                     [o for o in cockpit if o.type == "MESH" and o.name.startswith(TUB_PREFIX)]
    structure = Structure(structure_objs)
    # 感度: 前デフ（足元の床の下）を脚・ペダルの相手から外した場合（足元の床を前デフの上だけ持ち上げる前提）
    structure_nodiff = Structure([o for o in structure_objs if not o.name.startswith(("Front drive casing", "Front diff output"))])
    floor_z = max((cp["Footwell | stamped treads"].matrix_world @ Vector(c)).z
                  for c in cp["Footwell | stamped treads"].bound_box)
    seat = cp["SEAT_H_POINT"].matrix_world.translation.copy()

    # ---- 03c の着座（今の運転席）を再現して基準の値を取る
    from controls import PEDAL_FACES
    from seated_pose import pose_character
    hub_m = cp["STEER_HR"].matrix_world
    eye03 = pose_character(rig, hub_m.translation, hub_m.to_quaternion() @ Vector((0, 0, 1)), PEDAL_FACES,
                           cp["DRIVER_HIP"].matrix_world.translation)
    assert (eye03 - cp["DRIVER_EYE"].matrix_world.translation).length < 1e-4, "03c の着座が再現できない"
    cap = meshes.capture()
    hip03 = poser.point("Hips")
    bottom03 = buttock_bottom(cap, meshes.cls, hip03)
    baseline = {
        "back_angle": back_angle(poser),
        "hip": r(hip03), "eye": r(eye03),
        "buttock_bottom_z": r(bottom03), "buttock_gap": bottom03 - floor_z + args.seat_offset,
        "seat_offset": args.seat_offset,
        "hip_above_floor": hip03.z - floor_z,
        "ankle_above_floor": {s: poser.point("Hill_" + s).z - floor_z for s in "LR"},
        "ankle_x": {s: poser.point("Hill_" + s).x for s in "LR"},
        "hip_seat_dy": hip03.y - seat.y,
        "shoulder_z": (poser.point("Arm_L").z + poser.point("Arm_R").z) / 2,
        "elbow_z": (poser.point("ForeArm_L").z + poser.point("ForeArm_R").z) / 2,
        "helmet_top_z": float(cap["head"][:, 2].max()),
        "knee_interior": {s: interior_angle(poser.point("Leg_" + s), poser.point("Shin_" + s), poser.point("Hill_" + s)) for s in "LR"},
        "elbow_interior": {s: interior_angle(poser.point("Arm_" + s), poser.point("ForeArm_" + s), poser.point("HAND_" + s)) for s in "LR"},
    }
    head03 = structure.nearest(cap["head"], 1.0)
    baseline["head_gap_mm"] = head03[0] * 1000
    baseline["head_nearest"] = head03[1]
    print("03c の着座:", json.dumps({k: (r(v) if isinstance(v, float) else v) for k, v in baseline.items()
                                     if not isinstance(v, dict)}, ensure_ascii=False), flush=True)
    baseline_objs = []
    if not args.no_render:
        bake_col = bpy.data.collections.new("baked")
        scene.collection.children.link(bake_col)
        baseline_objs = bake(("DRIVER:BODY", "DRIVER:GLOVES") + HEAD_MESHES, "base", Vector((0, 0, 0)), bake_col)

    cabin = measure_cabin(structure, exterior_names, cockpit, baseline)

    # ---- 角度ごと
    study = Study(scene, poser, meshes, f2, baseline, PEDAL_FACES)
    rows = []
    poses = {}
    for theta in angles:
        knee_scan = []
        best = None
        for knee, hub_dist in [(k, h) for h in HUBS for k in KNEES]:
            try:
                pose = study.pose(theta, knee, hub_dist)
            except ValueError as error:
                knee_scan.append({"knee": knee, "hub": hub_dist, "error": str(error)})
                continue
            if min(pose["elbow_interior"].values()) < ELBOW_MIN:
                knee_scan.append({"knee": knee, "hub": hub_dist, "elbow": pose["elbow_interior"]["R"],
                                  "skipped": f"肘の内角が {ELBOW_MIN:.0f}° 未満"})
                continue
            fit = Fit(structure, pose, seat.y, baseline["hip_seat_dy"], floor_z)
            found = search(fit)
            comb = found["combined"]
            # 視界は倍率を上げると悪くなる側の条件なので、最小の倍率で腰を置ける範囲の中で確かめる
            view_dy = None
            if comb:
                lo_dy, hi_dy = comb["dy_range"]
                okv = [float(dy) for dy in np.round(np.arange(lo_dy, hi_dy + 1e-9, 0.005), 4)
                       if fit.view(comb["s"], dy, quick=True)["ok"]]
                if okv:
                    view_dy = okv[len(okv) // 2]
                    comb["dy"] = view_dy
            knee_scan.append({"knee": knee, "hub": hub_dist, "s": comb and comb["s"], "dy": comb and comb["dy"],
                              "view_ok": view_dy is not None,
                              "elbow": pose["elbow_interior"]["R"],
                              "each": {k: v["s"] for k, v in found["each"].items()}, "beta": pose["beta"]})
            print(f"  θ={theta} 膝 {knee} ハブ {hub_dist}: s={comb and comb['s']} 視界 {view_dy is not None}", flush=True)
            if comb and (best is None or (view_dy is not None, -comb["s"]) > (best[3], -best[2]["combined"]["s"] + 1e-9)):
                best = (knee, pose, found, view_dy is not None)
        knee, pose, found, _ = best
        poses[theta] = (knee, pose["hub_dist"], pose)
        fit = Fit(structure, pose, seat.y, baseline["hip_seat_dy"], floor_z)
        nodiff = search(Fit(structure, pose, seat.y, baseline["hip_seat_dy"], floor_z, structure_nodiff))
        row = {"theta": theta, "knee_chosen": knee, "hub_chosen": pose["hub_dist"], "knee_scan": knee_scan,
               "without_front_diff": nodiff["combined"], "back_angle": pose["back_angle"], "beta": pose["beta"],
               "hip_above_floor": pose["hip_above_floor"], "eye_above_hip": pose["eye"].z - pose["hip"].z,
               "helmet_top_above_floor": pose["helmet_top"] - pose["hip"].z + pose["hip_above_floor"],
               "rim_thigh_gap_mm": pose["rim_thigh_gap"] * 1000, "rim_thigh_part": pose["rim_thigh_part"],
               "rim_top_elevation_deg": pose["rim_top_elevation"],
               "shoulder_to_hub": pose["shoulder_to_hub"], "elbow_interior": pose["elbow_interior"],
               "knee_interior": pose["knee_interior"], "body_width": pose["body_width"],
               "pads": pose["pads"], "hub_rel_hip": r(pose["hub"] - pose["hip"]),
               "eye_rel_hip": r(pose["eye"] - pose["hip"]),
               "search": found}
        comb = found["combined"]
        if comb:
            s, dy = comb["s"], comb["dy"]
            row["at_min"] = fit.report(s, dy)
            row["view_at_min"] = fit.view(s, dy)
            row["view_ok_at_min"] = row["view_at_min"]["ok"]
            if not row["view_ok_at_min"]:
                s2, dy2 = view_search(fit, s)
                row["min_with_view"] = {"s": s2, "dy": dy2}
                if s2 is not None:
                    row["at_min_with_view"] = fit.report(s2, dy2)
                    row["view_at_min_with_view"] = fit.view(s2, dy2)
        rows.append(row)
        print(f"θ={theta}: ", json.dumps({"s": comb and comb["s"], "dy": comb and comb["dy"],
                                          "each": {k: v["s"] for k, v in found["each"].items()},
                                          "failing": comb and comb["failing_just_below"],
                                          "knee": knee, "hub": pose["hub_dist"], "without_front_diff": nodiff["combined"] and nodiff["combined"]["s"],
                                          "beta": pose["beta"], "rim_thigh_mm": round(pose["rim_thigh_gap"] * 1000, 1),
                                          "view_ok": row.get("view_ok_at_min")}, ensure_ascii=False), flush=True)

    # ---- 推奨（絵）: 指定の角度・倍率で、条件を全部満たす ΔY の範囲の中央に座らせる
    rec = args.recommend
    s_rec = args.scale
    rec_knee, rec_hub, rec_pose = poses[rec]
    rec_fit = Fit(structure, rec_pose, seat.y, baseline["hip_seat_dy"], floor_z)
    ok_dy = [float(dy) for dy in np.round(np.arange(-0.30, 0.3001, 0.005), 4) if rec_fit.ok(s_rec, dy)]
    assert ok_dy, f"背もたれ {rec}° で ×{s_rec} を満たす腰の位置が無い"
    dy_rec = ok_dy[len(ok_dy) // 2]
    rec_report = rec_fit.report(s_rec, dy_rec)
    rec_view = rec_fit.view(s_rec, dy_rec)
    rec_sweep = rec_fit.glove_sweep(s_rec, dy_rec)
    print("手袋（±270°）", json.dumps(rec_sweep, ensure_ascii=False), flush=True)
    assert rec_view["ok"], rec_view
    print("推奨", json.dumps({"theta": rec, "s": s_rec, "dy": dy_rec, "dy_ok": [min(ok_dy), max(ok_dy)],
                              "head_mm": round(rec_report["head_gap_mm"], 1), "road_m": rec_view["nearest_visible_road_m"]},
                             ensure_ascii=False), flush=True)

    result = {"assumptions": {k: v for k, v in globals().items() if k.isupper() and isinstance(v, (int, float, tuple, str))},
              "size_now": SIZE, "floor_z": floor_z, "seat_h_point": r(seat), "baseline_03c": baseline,
              "cabin": cabin, "rows": rows,
              "recommended": {"theta": rec, "knee": rec_knee, "hub": rec_hub, "s": s_rec, "dy": dy_rec, "dy_ok": [min(ok_dy), max(ok_dy)],
                              "report": rec_report, "view": rec_view, "glove_sweep": rec_sweep}}

    def default(o):
        if isinstance(o, (Vector,)):
            return r(o)
        if isinstance(o, np.ndarray):
            return None
        if isinstance(o, (np.floating, np.integer)):
            return float(o)
        if isinstance(o, np.bool_):
            return bool(o)
        return str(o)

    path = Path(args.json)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(result, indent=1, ensure_ascii=False, default=default) + "\n")
    print("JSON", path, flush=True)

    if args.no_render:
        return
    study.pose(rec, rec_knee, rec_hub)  # 推奨の角度に座らせ直す（同じ姿勢）
    T = Vector(rec_fit.offset(s_rec, dy_rec))
    bake_col = bpy.data.collections["baked"]
    rec_objs = bake(("DRIVER:BODY", "DRIVER:GLOVES") + HEAD_MESHES, "rec", T, bake_col)
    rep = rec_report
    sz = {k: v * s_rec for k, v in SIZE.items()}
    info = {
        "current_title": "今の大きさ（×1.00）",
        "current_sub": f"全長 2.80 × 全高 1.40 m・背もたれ 約 {baseline['back_angle']:.0f}°・ヘルメットの上 {baseline['head_gap_mm']:.0f} mm",
        "scaled_title": f"推奨 ×{s_rec:.2f}（背もたれ {rec:.0f}°）",
        "scaled_sub": f"全長 {m2(sz['length'])} × 全幅 {m2(sz['width'])} × 全高 {m2(sz['height'])} m・WB {m2(sz['wheelbase'])} m・"
                      f"ヘルメットの上 {rep['head_gap_mm']:.0f} mm",
        "footer": "左右とも同じ縮尺。運転手（身長 1.70 m）は拡大していない。車は原点（前後車軸の中点の真下）まわりに一様に拡大。",
    }
    res = render_side(scene, exterior_collection, s_rec, rec, rec_objs, dy_rec, baseline_objs, Path(args.image), info)
    print("画像", args.image, res, flush=True)


if __name__ == "__main__":
    main()
