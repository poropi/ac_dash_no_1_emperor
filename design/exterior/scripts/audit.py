"""完成した外装の静止時形状を、Blender の評価済みメッシュから採寸する。"""
from collections import defaultdict
from math import acos, degrees, floor
from pathlib import Path

import bpy
import numpy as np


MATERIALS = {
    "paint", "plastic_white", "canopy_blue", "trim_black", "frame_black",
    "metal", "chrome", "damper_yellow", "glass_light", "glass_light_red", "glass_head_reflector", "light_emit", "tyre", "rim",
}
WHEELS = ("LF", "RF", "LR", "RR")
# 浮動小数の座標変換にのみ適用する丸め幅。1 µm。
EPS = 1e-6


def unit(a):
    return a / np.linalg.norm(a)


def angle(a, b):
    return degrees(acos(np.clip(unit(a) @ unit(b), -1., 1.)))


def collect(root):
    """モディファイア適用後の座標・面のマテリアル・アクティブ UV をまとめて取得する。"""
    graph = bpy.context.evaluated_depsgraph_get()
    parts = {}
    for obj in sorted(root.children_recursive, key=lambda child: child.name):
        if obj.type != "MESH":
            continue
        evaluated = obj.evaluated_get(graph)
        mesh = evaluated.to_mesh()
        try:
            coords = np.empty(len(mesh.vertices) * 3, dtype=np.float32)
            mesh.vertices.foreach_get("co", coords)
            world = np.asarray(evaluated.matrix_world)
            coords = coords.reshape(-1, 3) @ world[:3, :3].T + world[:3, 3]
            mesh.calc_loop_triangles()
            loop_ids = np.empty(3 * len(mesh.loop_triangles), dtype=np.int32)
            vertex_ids = np.empty_like(loop_ids)
            slots = np.empty(len(mesh.loop_triangles), dtype=np.int32)
            mesh.loop_triangles.foreach_get("loops", loop_ids)
            mesh.loop_triangles.foreach_get("vertices", vertex_ids)
            mesh.loop_triangles.foreach_get("material_index", slots)
            uv_layer = mesh.uv_layers.active
            if uv_layer is not None:
                uv = np.empty(len(mesh.loops) * 2, dtype=np.float32)
                uv_layer.data.foreach_get("uv", uv)
                uv = uv.reshape(-1, 2)[loop_ids.reshape(-1, 3)].astype(float)
            else:
                uv = None
            parts[obj.name] = dict(
                obj=obj, coords=coords, triangles=vertex_ids.reshape(-1, 3),
                slots=slots, materials=[m.name if m else "" for m in mesh.materials],
                uv=uv,
            )
        finally:
            evaluated.to_mesh_clear()
    return parts


def group_points(parts, objects, materials=None):
    groups = []
    for obj in objects:
        item = parts.get(obj.name)
        if item is None:
            continue
        if materials is None:
            groups.append(item["coords"])
        else:
            ids = [i for i, name in enumerate(item["materials"]) if name in materials]
            subset = item["triangles"][np.isin(item["slots"], ids)]
            if subset.size:
                groups.append(item["coords"][np.unique(subset)])
    return np.concatenate(groups) if groups else np.empty((0, 3))


def double_area(tris):
    a, b = tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    return a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]


def overlap(a, b):
    """正の面積での交差を、両三角形の全辺を軸とする分離軸定理で判定する。"""
    for tri in (a, b):
        edges = np.roll(tri, 1, axis=0) - tri
        axes = edges[:, [1, 0]].copy()
        axes[:, 0] *= -1
        axlen = np.linalg.norm(axes, axis=1)
        pa, pb = a @ axes.T, b @ axes.T
        depth = np.minimum(pa.max(0), pb.max(0)) - np.maximum(pa.min(0), pb.min(0))
        if np.any(depth <= 1e-10 * axlen):
            return False
    return True


def paint_overlaps(uvs):
    # UV グリッドで候補を絞る。セルをまたぐ対も一度だけ比較する。
    bins = defaultdict(list)
    conflicts = []
    lo, hi = uvs.min(axis=1), uvs.max(axis=1)
    for i, (a, b) in enumerate(zip(lo, hi)):
        cells = [(x, y) for x in range(floor(a[0] * 32), floor(b[0] * 32) + 1)
                 for y in range(floor(a[1] * 32), floor(b[1] * 32) + 1)]
        candidates = {j for cell in cells for j in bins[cell]}
        for j in candidates:
            extent = np.minimum(b, hi[j]) - np.maximum(a, lo[j])
            if np.all(extent > 1e-10) and overlap(uvs[i], uvs[j]):
                conflicts.append((j, i))
        for cell in cells:
            bins[cell].append(i)
    return conflicts


def uv_check(parts, errors):
    uvs, geometry, names = [], [], []
    no_uv, invalid_uv, flat_uv = [], [], []
    for name, p in parts.items():
        uv = p["uv"]
        if uv is None:
            no_uv.append(name)
            continue
        if not np.isfinite(uv).all():
            invalid_uv.append(name)
            continue
        flat = np.abs(double_area(uv)) < 1e-14
        if flat.any():
            flat_uv.append((name, int(flat.sum())))
        if "paint" not in p["materials"]:
            continue
        selected = p["slots"] == p["materials"].index("paint")
        if not np.any(selected):
            continue
        p_uv = uv[selected]
        names.extend([name] * len(p_uv))
        uvs.append(p_uv)
        geometry.append(p["coords"][p["triangles"][selected]])
    for issue, affected in [("UV 層なし", no_uv), ("UV 座標が非有限", invalid_uv), ("UV の面積がゼロ", flat_uv)]:
        if affected:
            errors.append(f"{issue} {affected}")
    if not uvs:
        errors.append("検査できる paint の面がない")
        return "塗装面を検出できませんでした。"
    all_uvs, xyz = np.concatenate(uvs), np.concatenate(geometry)
    bounds = all_uvs.min(axis=(0, 1)), all_uvs.max(axis=(0, 1))
    if min(bounds[0]) < -1e-7 or max(bounds[1]) > 1 + 1e-7:
        errors.append("塗装 UV が 0–1 の外にある")
    pairs = paint_overlaps(all_uvs)
    if pairs:
        counts = defaultdict(int)
        for i, j in pairs:
            counts[tuple(sorted([names[i], names[j]]))] += 1
        errors.append("正の面積で重なる塗装 UV " + str(dict(counts)))
    # 三角形の接平面に 2D 基底を置き、UV 写像の最大・最小伸びの比を計算。
    e1, e2 = xyz[:, 1] - xyz[:, 0], xyz[:, 2] - xyz[:, 0]
    a = np.linalg.norm(e1, axis=1)
    b = np.linalg.norm(np.cross(e1, e2), axis=1)
    good = (a > 1e-12) & (b > 1e-12) & (np.abs(double_area(all_uvs)) > 1e-13)
    densities = ""
    if np.any(good):
        a, b, e1, e2 = a[good], b[good], e1[good], e2[good]
        tangent = np.zeros((len(a), 2, 2))
        tangent[:, 0, 0], tangent[:, 1, 0], tangent[:, 1, 1] = a, (e1 * e2).sum(1)/a, b/a
        uv_good = all_uvs[good]
        mapped = np.stack([uv_good[:, 1] - uv_good[:, 0], uv_good[:, 2] - uv_good[:, 0]], axis=1)
        singular = np.linalg.svd(np.linalg.solve(tangent, mapped), compute_uv=False)
        aspect = singular[:, 0]/singular[:, 1]
        order = np.argsort(aspect)
        weights = np.cumsum(b[order])
        q95 = aspect[order[np.searchsorted(weights, weights[-1] * .95)]]
        densities = f" 実面積で重みづけした異方伸長率（面内の最大伸び÷最小伸び、理想は1）の95百分位は {q95:.4f}、最大は {aspect.max():.4f}。"
    return (f"UV 層あり {len(parts)-len(no_uv)}/{len(parts)} メッシュ。塗装 {len(all_uvs):,} 三角形の U は "
            f"{bounds[0][0]:.5f}–{bounds[1][0]:.5f}、V は {bounds[0][1]:.5f}–{bounds[1][1]:.5f}。"
            f"辺または点だけの接触を除く重複は {len(pairs)} 対。{densities}")


def connected_pieces(part):
    """同一オブジェクト内の複数の管・軸受をポリゴンの接続で分ける。"""
    owner = list(range(len(part["coords"])))
    def find(i):
        while owner[i] != i:
            owner[i] = owner[owner[i]]
            i = owner[i]
        return i
    for a, b, c in part["triangles"]:
        a, b, c = map(int, (a, b, c))
        owner[find(b)] = owner[find(a)] = find(c)
    clusters = defaultdict(list)
    for i in range(len(owner)):
        clusters[find(i)].append(i)
    return [part["coords"][ids] for ids in clusters.values()]


def winding_check(parts, errors):
    """辺を共有する面の向きと、各閉じた連結部品の符号付き体積を検査する。"""
    reverse, bad_seams, closed_count, open_count = [], [], 0, 0
    for name, part in parts.items():
        triangles = part["triangles"]
        edges = np.concatenate([triangles[:,[0,1]],triangles[:,[1,2]],triangles[:,[2,0]]])
        # 頂点番号を整列させる前の向きは別途保持。共有辺で逆方向になることを確かめる。
        keys = edges.min(axis=1).astype(np.int64) * len(part["coords"]) + edges.max(axis=1)
        uniq, inverse, counts = np.unique(keys, return_inverse=True, return_counts=True)
        signs = np.where(edges[:,0]<edges[:,1],1,-1)
        winding = np.bincount(inverse,weights=signs)
        conflicts = np.count_nonzero((counts == 2) & (np.abs(winding) > .5))
        if conflicts:
            bad_seams.append((name,int(conflicts)))
        # 連結成分ごとに閉鎖を判定し、各成分の近くに原点を設定して桁落ちを防ぐ。
        owner = list(range(len(part["coords"])))
        def find(i):
            while i != owner[i]:
                owner[i] = owner[owner[i]]
                i = owner[i]
            return i
        for a,b,c in triangles:
            a,b,c = int(a),int(b),int(c)
            owner[find(a)] = owner[find(b)] = find(c)
        labels = np.asarray([find(i) for i in range(len(owner))])
        islands = labels[triangles[:,0]]
        boundary = set(labels[uniq[counts != 2] // len(owner)])
        # すべての三角形に同じ原点を使っても閉成分の符号付き体積は不変。
        xyz = part["coords"][triangles] - part["coords"].mean(axis=0)
        volume = (xyz[:,0]*np.cross(xyz[:,1],xyz[:,2])).sum(1)/6.
        by_island = np.bincount(islands,weights=volume)
        for identity in np.unique(islands):
            if identity in boundary:
                open_count += 1
                continue
            closed_count += 1
            if by_island[identity] < -1e-12:
                reverse.append((name,round(by_island[identity],10)))
    if reverse:
        errors.append(f"閉じた部品の法線が内向き {reverse}")
    if bad_seams:
        errors.append(f"共有辺で面の向きが食い違う箇所 {bad_seams}")
    return (f"共有辺で面の向きが食い違う箇所は {sum(n for _,n in bad_seams)} 辺。"
            f"閉じた {closed_count} 成分で符号付き体積を調べ、内向きは {len(reverse)} 成分。"
            f"開いた縁または非多様体の辺を含む {open_count} 成分には体積による内外判定を適用していない。")


def physical_joints(parts, hp, errors):
    """実物の管の切断面の中心と、穴を持つカラーの対称中心を計測する。"""
    measured = []
    for wheel, data in hp["wheels"].items():
        p = {k:np.asarray(v) for k, v in data["points"].items()}
        def item(label):
            name = label+"_"+wheel
            if name not in parts:
                errors.append(f"実体計測に必要な {name} が見つからない")
                return []
            return connected_pieces(parts[name])

        def record(name, point, actual):
            delta = float(np.linalg.norm(actual-point))
            measured.append((wheel, name, delta))
            if delta > .001:
                errors.append(f"{wheel} {name} の物理的な取付中心に {delta*1000:.3f} mm の差")

        def tube_ends(name, connected, start, end):
            if not connected:
                return
            axis = unit(end-start)
            cuts = []
            for coords in connected:
                projected = coords @ axis
                lo, hi = projected.min(), projected.max()
                # 円周上の等間隔頂点から両切断面の中心を復元。向きは正本で定める。
                a = coords[projected <= lo+1e-6]
                b = coords[projected >= hi-1e-6]
                if min(len(a), len(b)) >= 6:
                    a, b = a.mean(0), b.mean(0)
                    cuts.append((np.linalg.norm(a-start)+np.linalg.norm(b-end),a,b))
            if not cuts:
                errors.append(f"{wheel} {name} に一対の円形切断面を検出できない")
                return
            _, a, b = min(cuts, key=lambda c:c[0])
            record(name+" 始端",start,a)
            record(name+" 終端",end,b)

        for level in ("UP","LO"):
            connected = item("Wishbone"+level)
            for suffix in ("F", "R"):
                at = "ARM_"+level+"_IN_"+suffix
                tube_ends(at,connected,p[at],p["ARM_"+level+"_OUT"])
        tube_ends("SHAFT",item("Driveshaft"),p["SHAFT_IN"],p["SHAFT_OUT"])
        for name, label in [("TIEROD_IN","LinkBearings"),("TIEROD_OUT","LinkBearings"),
                            ("DAMPER_TOP","UpperShockEye"),("DAMPER_BOT","LowerShockEye")]:
            if not (connected := item(label)):
                continue
            # 対称な取付アイの外接範囲の中心。Z 方向に非対称なボルトも
            # 同じオブジェクトに入る場合、正本の点に最も近い部品中心を採る。
            centres = [(coords.max(0)+coords.min(0))/2 for coords in connected]
            record(name,p[name],min(centres,key=lambda q:np.linalg.norm(q-p[name])))
    return measured


def node_checks(root, parts, hp, errors):
    transforms = []
    reaches = []
    springs = []
    node_errors = []

    def check_node(name, parent, origin, towards=None, local_axis=(-1, 0, 0)):
        obj = bpy.data.objects.get(name)
        if obj is None:
            node_errors.append(f"{name} が見つからない")
            return None
        if obj.type != "EMPTY" or not obj.parent or obj.parent.name != parent:
            node_errors.append(f"{name} の型または親が異なる")
        mat = np.array(obj.matrix_world)
        delta = np.linalg.norm(mat[:3, 3] - origin)
        axis_delta = 0
        if towards is not None:
            axis_delta = angle(mat[:3, :3] @ local_axis, towards - origin)
        transforms.append((name, delta, axis_delta))
        return obj

    for wheel, data in hp["wheels"].items():
        p = {name: np.asarray(pos) for name, pos in data["points"].items()}
        centre = np.array(data["wheel_centre"])
        wheel_name, susp = "WHEEL_" + wheel, "SUSP_" + wheel
        wheel_obj = check_node(wheel_name, "ROOT", centre)
        check_node(susp, "ROOT", centre)
        if wheel_obj:
            rotation = np.asarray(wheel_obj.matrix_world)[:3, :3]
            if angle(rotation[:, 0], (1, 0, 0)) > .01:
                node_errors.append(f"{wheel_name} の回転軸が世界 +X と一致しない")
        tie = "TIEROD" if wheel[-1] == "F" else "TOELINK"
        declarations = [
            ("ARM_UP", "ROOT", (p["ARM_UP_IN_F"]+p["ARM_UP_IN_R"])/2, susp, p["ARM_UP_OUT"]),
            ("ARM_LO", "ROOT", (p["ARM_LO_IN_F"]+p["ARM_LO_IN_R"])/2, susp, p["ARM_LO_OUT"]),
            (tie, susp, p["TIEROD_OUT"], "ROOT", p["TIEROD_IN"]),
            ("DAMPER_TOP", "ROOT", p["DAMPER_TOP"], "ARM_LO_"+wheel, p["DAMPER_BOT"]),
            ("DAMPER_ROD", "ARM_LO_"+wheel, p["DAMPER_BOT"], "ROOT", p["DAMPER_TOP"]),
            ("SHAFT", "ROOT", p["SHAFT_IN"], susp, p["SHAFT_OUT"]),
        ]
        for kind, parent, start, target_parent, end in declarations:
            name = kind + "_" + wheel
            obj = check_node(name, parent, start, end)
            check_node("DIR_" + name, target_parent, end)
            if not obj:
                continue
            coords = group_points(parts, obj.children)
            if not coords.size:
                node_errors.append(f"{name} の直下にメッシュがない")
                continue
            axis = unit(end-start)
            z = np.asarray(obj.matrix_world)[:3, 2]
            vertical = np.array([0., 0., 1.])
            expected_up = vertical - axis * axis[2]
            if np.linalg.norm(expected_up) > 1e-7 and angle(expected_up, z) > .1:
                node_errors.append(f"{name} のローカル +Z のロールが指定と異なる")
            if kind not in ("DAMPER_TOP", "DAMPER_ROD"):
                length = np.linalg.norm(end - start)
                travel = (coords - start) @ axis
                # パイプの端面または球関節が目標の軸直交面に達しているか。
                deficit = max(0., length - travel.max())
                reaches.append((name, deficit))
                if deficit > .001:
                    errors.append(f"{name} の先端が DIR の面に {deficit*1000:.3f} mm 届かない")
        top, bot = p["DAMPER_TOP"], p["DAMPER_BOT"]
        axis = unit(bot-top)
        length = np.linalg.norm(bot-top)
        # Find bearing surfaces on the actual faces at the coil's mean radius.
        def seat_face(name, deepest):
            part = parts[name+"_"+wheel]
            d = part["coords"]-top
            stations = d @ axis
            candidates = []
            for tri in part["triangles"]:
                t = stations[tri]
                r = np.linalg.norm(np.cross(d[tri], axis), axis=1)
                if np.ptp(t)<1e-6 and r.min() < hp["spring"]["coil_r"] < r.max():
                    candidates.append(t.mean())
            if not candidates:
                raise ValueError(f"{wheel} {name} にコイル中心径を支える平面がありません")
            return (max if deepest else min)(candidates)
        upper = seat_face("AdjusterAndUpperSeat", True)
        lower = seat_face("LowerSpringSeat", False)
        spring = check_node("SPRING_"+wheel, "DAMPER_TOP_"+wheel, top+axis*upper, bot, (0, 0, 1))
        if spring:
            coords = group_points(parts, spring.children_recursive)
            if coords.size:
                t = (coords-top) @ axis
                springs.append((wheel, length, t.min(), t.max(), upper, length-lower))
                if max(abs(t.min()-upper), abs(t.max()-lower)) > .00001:
                    errors.append(f"{wheel} のばね端と受け面の差が 0.01 mm 超")
            else:
                node_errors.append(f"{spring.name} にばねメッシュがない")
    if node_errors:
        errors.extend(node_errors)
    worst = max(transforms, key=lambda item: item[1], default=("", 0, 0))
    worst_angle = max(transforms, key=lambda item: item[2], default=("", 0, 0))
    if worst[1] > .001:
        errors.append(f"{worst[0]} の原点と正本の差が {worst[1]*1000:.3f} mm")
    if worst_angle[2] > .1:
        errors.append(f"{worst_angle[0]} の軸ずれ {worst_angle[2]:.4f}°")
    return transforms, reaches, springs, worst, worst_angle


def audit(root, mats, hp, out, scale):
    bpy.context.view_layer.update()
    out = Path(out)
    parts = collect(root)
    errors = []
    members = {obj.name for obj in root.children_recursive}
    strays = [o.name for o in bpy.context.scene.objects if o.type == "MESH" and o.name not in members]
    if strays:
        errors.append(f"ROOT 外のメッシュ {strays}")
    if root.name != "ROOT" or root.parent or root.type != "EMPTY" or not np.allclose(root.matrix_world, np.eye(4), atol=EPS):
        errors.append("ROOT の型・名前・親・原点・座標軸のいずれかが異なる")
    forbidden = sorted(name for name in members if name.startswith(("WHEEL_", "SUSP_", "STEER_", "ARROW_"))
                       and name not in {prefix+w for prefix in ("WHEEL_", "SUSP_") for w in WHEELS})
    if forbidden:
        errors.append(f"予約された名前を使用 {forbidden}")
    used = set()
    for name, p in parts.items():
        if p["obj"].children:
            errors.append(f"{name} のメッシュに子がある")
        valid = all(0 <= idx < len(p["materials"]) for idx in np.unique(p["slots"]))
        if not valid:
            errors.append(f"{name} にマテリアルを割り当てていない面がある")
        used.update(p["materials"])
    if used - MATERIALS:
        errors.append(f"許可外のマテリアル {sorted(used-MATERIALS)}")
    for side, sign in [("L", -1), ("R", 1)]:
        for lamp in ("HEAD", "TAIL", "BRAKE", "REVERSE"):
            name = f"LIGHT_{lamp}_{side}"
            if name not in parts or "light_emit" not in parts[name]["materials"] or parts[name]["coords"][:, 0].mean() * sign <= 0:
                errors.append(f"{name} の発光面、材質または左右位置が異なる")
    placeholder = parts.get("INTERIOR_PLACEHOLDER")
    if placeholder is None or set(placeholder["materials"]) != {"trim_black"}:
        errors.append("仮床の名前または材質が異なる")

    world = np.concatenate([part["coords"] for part in parts.values()])
    span = np.ptp(world, axis=0)
    dims = []
    def dim(label, value, nominal, tol=.020):
        nominal *= scale
        dims.append((label, value, nominal, tol))
        if abs(value-nominal) > tol + EPS:
            errors.append(f"{label} {value*1000:.2f} mm、指定 {nominal*1000:.2f} ± {tol*1000:.2f} mm")

    dim("全長（前後端）", span[1], 2.8)
    dim("全幅（モデル全体）", span[0], 1.55)
    dim("全高（接地面から最上部）", world[:, 2].max(), 1.4)
    front_x = []
    front_shock = []
    shock_radii = []
    insertion = []
    positions = {}
    widths = {}
    for wheel, data in hp["wheels"].items():
        wheel_obj = bpy.data.objects.get("WHEEL_"+wheel)
        if not wheel_obj:
            continue
        tyre = group_points(parts, wheel_obj.children_recursive, {"tyre"})
        rim = group_points(parts, wheel_obj.children_recursive, {"rim"})
        front = wheel[-1] == "F"
        if not len(tyre) or not len(rim):
            errors.append(f"{wheel} のタイヤまたは白いリムの材質面を特定できない")
            continue
        # 表の数値を実測欄に流用しない。タイヤ外接範囲の中点を中心とする。
        positions[wheel] = (tyre.max(0) + tyre.min(0)) / 2
        centre = positions[wheel]
        widths[wheel] = tyre[:, 0].min(), tyre[:, 0].max()
        dim(f"{wheel} 車軸中心 Z（タイヤ形状から）", centre[2], .315 if front else .355)
        dim(f"{wheel} タイヤ外径（Z）", np.ptp(tyre[:, 2]), .630 if front else .710)
        dim(f"{wheel} タイヤ外径（Y）", np.ptp(tyre[:, 1]), .630 if front else .710)
        dim(f"{wheel} タイヤ幅", np.ptp(tyre[:, 0]), .2 if front else .27)
        dim(f"{wheel} 白リム外径（Z）", np.ptp(rim[:, 2]), .371)
        p = {k:np.array(v) for k, v in data["points"].items()}
        top, bot = p["DAMPER_TOP"], p["DAMPER_BOT"]
        axis = unit(bot - top)
        if front:
            for label, pts in [("タイヤ", tyre), ("リム", rim)]:
                inner = np.min(np.abs(pts[:, 0]))
                front_x.append((wheel, label, inner))
                if inner < .540*scale-EPS:
                    errors.append(f"{wheel} {label} 内面 |X| = {inner*1000:.4f} mm")
        subtree = []
        for node in ("DAMPER_TOP_", "DAMPER_ROD_"):
            obj = bpy.data.objects.get(node+wheel)
            if obj:
                subtree.extend(obj.children_recursive)
        for name in ("ShockTab_", "UpperMountClevis_"):
            subtree.append(bpy.data.objects[name+wheel])
        radii = []
        for obj in subtree:
            if obj.name not in parts:
                continue
            d = parts[obj.name]["coords"] - top
            radii.append((obj.name, np.linalg.norm(np.cross(d, axis), axis=1).max()))
        if radii:
            obj_name, radius = max(radii, key=lambda a:a[1])
            shock_radii.append((wheel, radius, max(r for name,r in radii if not name.startswith("CoilWire_"))))
            if front:
                front_shock.append((wheel, obj_name, radius, len(radii)))
            if radius > hp["spring"]["outer_r"]+EPS:
                errors.append(f"{wheel} の {obj_name} が軸半径 {radius*1000:.4f} mm")
        cyl, rod = parts.get("DamperCylinder_"+wheel), parts.get("PistonRod_"+wheel)
        if cyl and rod:
            ct = (cyl["coords"]-top) @ axis
            rt = (rod["coords"]-top) @ axis
            common = min(ct.max(), rt.max()) - max(ct.min(), rt.min())
            insertion.append((wheel, common))
            if common+EPS < (.100 if front else .090)*scale:
                errors.append(f"{wheel} ロッド差込長 {common*1000:.3f} mm")
        else:
            errors.append(f"{wheel} のシリンダーまたはロッドを特定できず差込長を測定できない")
    for a, b in [("LF","RF"),("LR","RR")]:
        if a in positions and b in positions:
            dim(a+"/"+b+" トレッド", abs(positions[b][0]-positions[a][0]),1.28)
    for a, b in [("LF","LR"),("RF","RR")]:
        if a in positions and b in positions:
            dim(a+"/"+b+" ホイールベース", abs(positions[b][1]-positions[a][1]),1.75)
    if "LR" in widths and "RR" in widths:
        dim("後輪外側間", widths["RR"][1]-widths["LR"][0],1.55)
    sills = [p["coords"] for p in parts.values() if p["obj"].get("audit_sill")]
    if sills:
        dim("左右の下フレーム管下端", np.concatenate(sills)[:, 2].min(),.220)
    transforms, reaches, springs, worst, worst_angle = node_checks(root, parts, hp, errors)
    physical = physical_joints(parts,hp,errors)
    worst_joint = max(physical,key=lambda row:row[-1],default=("","",0.))
    uv_report = uv_check(parts, errors)
    normal_report = winding_check(parts, errors)
    total = sum(len(p["triangles"]) for p in parts.values())
    biggest = max(parts, key=lambda n: len(parts[n]["coords"]))
    max_vertices = len(parts[biggest]["coords"])
    if total >= 300000 or max_vertices > 60000:
        errors.append("メッシュ予算の超過または運転席用の三角形枠が残っていない")
    report = [
        "## 寸法", "",
        "単位は mm。Blender の評価済みメッシュの全頂点を世界座標へ変換して採寸した。タイヤの幅と外径はブロックを含む外接寸法、リム径は白い金属面の外径。白リムの参考径には、拡大前の画像測定範囲 365–377 mm の中央値に車体の倍率を掛けた。",
        "", "| 項目 | 指定・参考 | 実測 | 差 |","|---|---:|---:|---:|",
        *[f"| {label} | {expected*1000:.1f} | {v*1000:.2f} | {(v-expected)*1000:+.2f} |" for label,v,expected,tol in dims],
        "", "## 足まわり", "",
        f"4 輪のダミーと DIR 計 {len(transforms)} 点を正本と照合した。原点の最大誤差は {worst[1]*1000:.5f} mm（`{worst[0]}`）。"
        f"動作ダミーの指向軸と指定方向の最大角度差は {worst_angle[2]:.5f}°（`{worst_angle[0]}`）。",
        "", f"実メッシュでは、上下 A アーム各2脚とシャフトの円形端面、タイロッド／トーリンクおよびダンパーの取付アイから {len(physical)} 箇所の中心を取得した。正本との差は最大 **{worst_joint[2]*1000:.5f} mm**（{worst_joint[0]}、{worst_joint[1]}）。",
        "", f"アーム・タイロッドまたはトーリンク・シャフト {len(reaches)} 本について、直属の子メッシュの最遠端を DIR 方向に投影した。"
        f"目標点を通る平面までの到達不足の最大は {max((v for _,v in reaches),default=0)*1000:.4f} mm。"
        "伸縮ダンパーは本体とロッドが組で両端を結ぶため、下表では両者の軸方向の重なりを測った。ばねの区間は上の取付中心を 0 とし、下の取付方向を正とする。",
        "", "| 車輪 | 取付間隔 mm | ばね上端 mm | ばね下端 mm | ロッド差込長 mm |",
        "|---|---:|---:|---:|---:|",
        *[f"| {w} | {length*1000:.3f} | {a*1000:.3f} | {b*1000:.3f} | {dict(insertion).get(w,float('nan'))*1000:.3f} |" for w,length,a,b,upper,lower in springs],
        "", "CSP 用の軸方向距離。各受けの環状平面をメッシュから特定し、アイ中心との距離を測った。",
        "", "| 車輪 | 上アイ → 上受け m | 下受け → 下アイ m | 静止コイル長 m |",
        "|---|---:|---:|---:|",
        *[f"| {w} | {upper:.6f} | {lower:.6f} | {b-a:.6f} |" for w,length,a,b,upper,lower in springs],
        "", "| 前輪 | タイヤ内面の最小 &#124;X&#124; mm | 白リム内面の最小 &#124;X&#124; mm | ダンパー最大半径 mm | 最大となった部品 |",
        "|---|---:|---:|---:|---|",
    ]
    inner_lookup = {(w,mat):x for w,mat,x in front_x}
    for w,name,radius,n in front_shock:
        report.append(f"| {w} | {inner_lookup[w,'タイヤ']*1000:.4f} | {inner_lookup[w,'リム']*1000:.4f} | {radius*1000:.4f} | `{name}`（{n} メッシュを検査） |")
    report += ["", "| 車輪 | コイルを含む最大半径 mm | コイル以外の最大半径 mm |","|---|---:|---:|",
               *[f"| {w} | {r*1000:.4f} | {hardware*1000:.4f} |" for w,r,hardware in shock_radii]]
    report += ["", "各輪の半径には、シリンダー、ロッド、それぞれの配下のばね・受け・アイ、および上下アイの固定金具を含めた。"
               "数値判定では浮動小数の座標変換に対して 0.001 mm の丸め幅を設けた。",
               "", "## 階層・材質・UV・メッシュ予算", "",
               f"ROOT 配下に {len(parts)} メッシュ。実際の材質は {', '.join(sorted(used))}。", "", uv_report, "", normal_report, "",
               f"合計 **{total:,} 三角形**。後日作る運転席に {300000-total:,} 三角形を残す。1 メッシュの最大は **{max_vertices:,} 頂点**（`{biggest}`）。",
               "", "### 自動検査の結果", ""]
    report += (["- " + message for message in errors] if errors else ["指定範囲の寸法、原点、階層、メッシュ親子、軸方向、前輪内面、ダンパー半径、ばね端、ロッド差込長、UV、三角形・頂点数の各検査に合格した。"])
    detail = ["## メッシュ別の頂点・三角形数", "", "| メッシュ名 | 親 | 頂点数 | 三角形数 |", "|---|---|---:|---:|"]
    for name, p in parts.items():
        detail.append(f"| `{name}` | `{p['obj'].parent.name}` | {len(p['coords']):,} | {len(p['triangles']):,} |")
    summary, table = "\n".join(report), "\n".join(detail)
    (out / "audit.md").write_text("# 外装の計測結果\n\n"+summary+"\n\n"+table+"\n", encoding="utf-8")
    return {"errors": errors, "summary": summary, "mesh_table": table}
