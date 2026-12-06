"""運転席の静止姿勢を検査する。外装は保存後のシーンだけにリンクする。"""
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np


GROUPS = ("仮床", "ケージ・車台管", "キャノピー・枠", "車輪・懸架", "エンジン・変速機・排気", "その他の外装")
RIG = ("COCKPIT_HR", "STEER_HR", "ARROW_RPM", "ARROW_OIL", "ARROW_TEMP",
       "ARROW_FUEL", "DRIVER_EYE", "SEAT_H_POINT", "DRIVER_HIP")


def group_for(name):
    if name == "INTERIOR_PLACEHOLDER":
        return 0
    if name in ("Lower sill tubes", "Chassis longerons", "Outer sill triangulation",
                "Main roll cage", "Rear bay tubes", "Wing stanchion tubes",
                "Chassis cross tubes", "Rear bulkhead diagonals"):
        return 1
    if name.startswith(("Canopy", "Quarter ", "Windscreen", "Formed windscreen", "Rear roof seal", "Cockpit sail")):
        return 2
    if name.endswith(("_LF", "_RF", "_LR", "_RR")):
        return 3
    if name.startswith(("Transaxle", "Gear case", "Sump stiffening", "Drain boss", "Gearbox",
                        "Differential", "Crankcase", "Cylinder", "Camshaft", "Cam cover",
                        "Head studs", "Three into", "Exhaust", "Coil leads", "Plug boots",
                        "Intake runners", "Inlet plenum", "Remote air intake", "Intake bellows",
                        "Header weld", "Stainless", "Silencer ", "Rolled tailpipe", "Accessory",
                        "Pulley", "Coolant", "Hose clips", "Engine retaining", "Oil filter",
                        "Filler plug", "Engine cradle")):
        return 4
    return 5


def link_vehicle(path):
    import bpy

    # 外装は複数の撮影用コレクションと、Scene直下の車体で構成される。
    with bpy.data.libraries.load(str(Path(path).resolve()), link=True) as (source, target):
        target.objects = list(source.objects)
    ext = [o for o in target.objects if o and o.type in {"MESH", "EMPTY"} and not o.get("photography_only")]
    collection = bpy.data.collections.new("Exterior reference")
    bpy.context.scene.collection.children.link(collection)
    for obj in ext:
        collection.objects.link(obj)
    bpy.context.view_layer.update()
    return ext


class Surface:
    def __init__(self, obj, deps):
        from mathutils.bvhtree import BVHTree
        self.name = obj.name
        evaluated = obj.evaluated_get(deps)
        mesh = evaluated.to_mesh()
        try:
            self.vert_count = len(mesh.vertices)
            mesh.calc_loop_triangles()
            self.points = np.array([evaluated.matrix_world @ v.co for v in mesh.vertices], dtype=np.float64)
            self.indices = np.array([list(t.vertices) for t in mesh.loop_triangles], dtype=np.int32)
        finally:
            evaluated.to_mesh_clear()
        self.triangles = self.points[self.indices]
        self.lo = self.points.min(axis=0)
        self.hi = self.points.max(axis=0)
        self.bvh = BVHTree.FromPolygons(self.points.tolist(), self.indices.tolist(), all_triangles=True)
        self._shells = None

    def shells(self):
        """同じ座標の分割法線・UVシームを溶接して、辺でつながる殻を識別。"""
        if self._shells is not None:
            return self._shells
        from mathutils.bvhtree import BVHTree
        _, aliases = np.unique(np.round(self.points, 8), return_inverse=True, axis=0)
        ids = aliases[self.indices]
        parent = list(range(len(ids)))

        def root(k):
            while parent[k] != k:
                parent[k] = parent[parent[k]]
                k = parent[k]
            return k

        edges = {}
        for i, (a, b, c) in enumerate(ids.tolist()):
            for u, v in ((a, b), (b, c), (c, a)):
                key = (u, v) if u < v else (v, u)
                if key in edges:
                    owner, count = edges[key]
                    parent[root(i)] = root(owner)
                    edges[key] = (owner, count + 1)
                else:
                    edges[key] = (i, 1)
        bands = {}
        for i in range(len(ids)):
            bands.setdefault(root(i), []).append(i)
        open_bands = {root(i) for i, count in edges.values() if count != 2}
        self._shells = []
        for leader, faces in bands.items():
            tri = self.triangles[faces]
            pp = tri.reshape(-1, 3)
            bvh = None
            if leader not in open_bands:
                bvh = BVHTree.FromPolygons(pp.tolist(), np.arange(len(pp)).reshape(-1, 3).tolist(), all_triangles=True)
            self._shells.append((pp.min(axis=0), pp.max(axis=0), tri[0].mean(axis=0), bvh))
        return self._shells


def contains_shell(shells_a, shells_b):
    # 交差が既に無い連結面の中/外は、その面上で一定。外側の閉殻ごとに判定。
    from mathutils import Vector
    directions = [Vector(v).normalized() for v in ((.873, .271, .459), (-.413, .856, .313), (.363, -.289, .881))]
    for low, high, _, bvh in shells_a:
        if bvh is None:
            continue
        for inner_low, inner_high, point, _ in shells_b:
            if np.any(inner_low < low - 1e-7) or np.any(inner_high > high + 1e-7):
                continue
            votes = 0
            for direction in directions:
                start = Vector(point)
                hits = 0
                while True:
                    loc, _, _, _ = bvh.ray_cast(start, direction)
                    if loc is None:
                        break
                    hits += 1
                    start = loc + direction * 2e-7
                votes += hits % 2
            if votes >= 2:
                return tuple(float(x) for x in point)
    return None


def inspect_winding(surfaces):
    """実際のメッシュの辺の表裏と、閉じた連結成分の符号付き体積を確認する。"""
    count, open_count = 0, 0
    problems = []
    for obj in surfaces:
        faces = obj.indices.tolist()
        edges = {}
        for i, face in enumerate(faces):
            for u, v in zip(face, (face[1], face[2], face[0])):
                edge = (u, v) if u < v else (v, u)
                edges.setdefault(edge, []).append((i, u < v))
        adjacent = [[] for _ in faces]
        open_faces = set()
        for entries in edges.values():
            if len(entries) == 2:
                (a, da), (b, db) = entries
                adjacent[a].append(b)
                adjacent[b].append(a)
                if da == db:
                    problems.append((obj.name, "隣接面の巻き順"))
            else:
                open_faces.update(i for i, _ in entries)
        todo = set(range(len(faces)))
        while todo:
            start = todo.pop()
            stack, component = [start], [start]
            while stack:
                for i in adjacent[stack.pop()]:
                    if i in todo:
                        todo.remove(i)
                        component.append(i)
                        stack.append(i)
            if any(i in open_faces for i in component):
                open_count += 1
                continue
            tri = obj.triangles[component]
            offset = tri[0, 0]
            t = tri - offset
            signed = np.einsum("ij,ij->i", t[:,0], np.cross(t[:,1], t[:,2])).sum() / 6
            if signed < -1.e-17:
                problems.append((obj.name, f"法線が内向き（体積 {signed:.8g} m³）"))
            count += 1
    if problems:
        for name, reason in set(problems):
            print(f"{name}: {reason}", flush=True)
        raise ValueError("運転席メッシュの表裏に不整合があります")
    return count, open_count


def inspect_intersections(cabin, car):
    failures = []
    for a in cabin:
        for b in car:
            if np.any(a.hi < b.lo) or np.any(b.hi < a.lo):
                continue
            hits = a.bvh.overlap(b.bvh)
            if hits:
                ia, ib = hits[0]
                point = (a.triangles[ia].mean(axis=0) + b.triangles[ib].mean(axis=0)) / 2
                failures.append((a.name, b.name, "面交差", tuple(np.round(point, 4))))
                continue
            # 完全内包には少なくとも一方の構成殻の全境界が他方に含まれる。
            sa, sb = a.shells(), b.shells()
            contained = contains_shell(sa, sb) or contains_shell(sb, sa)
            if contained is not None:
                failures.append((a.name, b.name, "閉殻内包", contained))
    if failures:
        for a, b, kind, p in failures:
            print(f"{kind}: {a} × {b} ({p})", flush=True)
        raise ValueError(f"外装との干渉 {len(failures)} 組")


def rig_and_materials(objects):
    import bpy
    from mathutils import Vector, Matrix
    root = bpy.data.objects.get(RIG[0])
    for name in RIG:
        obj = bpy.data.objects.get(name)
        assert obj is not None and obj.type == "EMPTY", f"{name} の空がありません"
    assert all(abs(v) < 1e-6 for row in (root.matrix_world - Matrix.Identity(4)) for v in row), "COCKPIT_HR が単位行列ではありません"
    owned = set(root.children_recursive) | {root}
    for ob in objects:
        assert ob in owned, f"{ob.name}: COCKPIT_HRの外です"
        assert ob.name in RIG or not ob.name.startswith(("WHEEL_", "SUSP_", "STEER_", "ARROW_", "DIR_")), ob.name
        assert ob.type in {"EMPTY", "MESH"}, f"保存用セットに {ob.type} {ob.name}"
    for name in RIG[1:6]:
        axis = bpy.data.objects[name]
        assert len(axis.children_recursive) and any(o.type == "MESH" for o in axis.children_recursive), f"{name} のメッシュなし"
        v = (axis.matrix_world.to_quaternion() @ Vector((0, 0, 1))).normalized()
        assert v.y > 0, f"{name}: +Zが前方を向いていません"
        assert max(abs(a) for a in axis.rotation_euler) < 1.e-6, f"{name}: 初期回転"
        # The named Z channel must actually turn the whole pivot in its own plane.
        rest = axis.matrix_world.copy()
        axis.rotation_euler.z = .375
        bpy.context.view_layer.update()
        expected = rest @ Matrix.Rotation(.375, 4, 'Z')
        assert max(abs(v) for row in (axis.matrix_world-expected) for v in row) < 1.e-6, name
        axis.rotation_euler.z = 0.
        bpy.context.view_layer.update()
    mats = {m for o in objects if o.type == "MESH" for m in o.data.materials}
    assert all(m and m.name.startswith("interior_") for m in mats), "材質の名前が規約と一致しません"
    images = {n.image for m in mats if m.node_tree for n in m.node_tree.nodes if getattr(n, "image", None)}
    assert all(i.packed_file is not None for i in images), "未パック画像があります"
    return len(mats), sorted(i.name for i in images)


def eye_measurements(cabin, car, origin):
    from mathutils import Vector
    def cast(drawables, ray, limit=100.):
        hits = []
        for shell in drawables:
            _, _, _, distance = shell.bvh.ray_cast(origin, ray, limit)
            if distance is not None:
                hits.append((distance, shell.name))
        return sorted(hits)

    roof = cast(car, Vector((0, 0, 1)))
    assert roof, "視点の真上に屋根がありません"
    gap, name = roof[0]
    roof_names = ("Canopy crown", "Engine cowl crown", "Formed windscreen")
    roof_hit = next(((d, n) for d, n in roof if n.startswith(roof_names)), None)
    assert roof_hit, "目の鉛直上にキャノピーまたはそれに続くルーフ面がありません"
    roof_d, roof_n = roof_hit
    assert roof_d >= .10, f"視点真上の屋根 {roof_n} まで {1000 * roof_d:.2f} mm"
    lines = [f"目の真上の屋根 `{roof_n}` の下面まで {roof_d*1000:.2f} mm。"
             f"途中の取付部も含めると最初に当たる外装は `{name}` で、"
             f"目から鉛直に {gap*1000:.2f} mm、地上高は {origin.z+gap:.4f} m。"]
    windows = {"Formed windscreen", "Canopy crown", "Quarter glazing -1", "Quarter glazing 1"}
    road_visible = False
    horizontal = False
    for road_distance in (None, 5., 10., 20.):
        ray = Vector((0, 1, 0)) if road_distance is None else Vector((0, road_distance, -origin.z)).normalized()
        limit = 20. if road_distance is None else (road_distance**2 + origin.z**2)**.5
        hits = cast(cabin + car, ray, limit)
        glass = any(n == "Formed windscreen" for _, n in hits)
        opaque = [(d, n) for d, n in hits if n not in windows]
        visible = glass and not opaque
        if road_distance is None:
            horizontal = visible
            target = "水平正面"
        else:
            road_visible |= visible
            target = f"{road_distance:.0f} m前方の路面（Z=0）"
        result = "風防を通り、遮蔽なし" if visible else (f"遮蔽面 `{opaque[0][1]}`" if opaque else "風防を通らない")
        lines.append(f"- {target}　{result}")
    assert horizontal and road_visible, "視点から前方を見通せません: " + " / ".join(lines)
    return lines[0] + "\n\n" + "\n".join(lines[1:])


def distance_worker(cabin, car, groups=None):
    """BlenderのPython ABIと混ぜず、外部PythonのNumbaで実三角形の距離を求める。"""
    paths = (os.getenv("COCKPIT_AUDIT_PYTHON"), "/usr/bin/python3", shutil.which("python3"),
             str(Path.home() / "miniforge3/bin/python3"))
    for py in paths:
        if py and Path(py).is_file() and subprocess.run(
            [py, "-B", "-c", "import numpy, numba"], capture_output=True
        ).returncode == 0:
            break
    else:
        raise RuntimeError("COCKPIT_AUDIT_PYTHON に NumPy・Numba のある Python を指定してください")
    arrays = {"cab": np.concatenate([o.triangles for o in cabin]),
              "cab_ids": np.concatenate([np.full(len(o.triangles), i) for i, o in enumerate(cabin)])}
    if groups is None:
        groups = [[o for o in car if group_for(o.name) == i] for i in range(len(GROUPS))]
    for i, group in enumerate(groups):
        selected = [(car.index(o), o) for o in group]
        arrays[f"g{i}"] = np.concatenate([o.triangles for _, o in selected])
        arrays[f"i{i}"] = np.concatenate([np.full(len(o.triangles), j) for j, o in selected])
    buf = io.BytesIO()
    np.savez(buf, **arrays)
    proc = subprocess.run([py, "-B", __file__, "--measure"], input=buf.getvalue(), stdout=subprocess.PIPE, check=True)
    return json.loads(proc.stdout)


def audit(out, exterior_path):
    """保存後の運転席シーンに外装をリンクし、検査した日本語のMarkdownを返す。"""
    import bpy
    bpy.context.view_layer.update()
    objects = list(bpy.context.scene.objects)
    mats, images = rig_and_materials(objects)
    ext = link_vehicle(exterior_path)
    deps = bpy.context.evaluated_depsgraph_get()
    cabin = [Surface(o, deps) for o in objects if o.type == "MESH"]
    car = [Surface(o, deps) for o in ext if o.type == "MESH"]
    print(f"外装 {len(car)} × 運転席 {len(cabin)} メッシュを検査", flush=True)
    inspect_intersections(cabin, car)
    print("面交差と閉殻の完全内包 0 組。部位別の最短距離を計算", flush=True)
    closed_shells, open_shells = inspect_winding(cabin)
    cap = sum(len(o.triangles) for o in cabin)
    ext_count = sum(len(o.triangles) for o in car)
    maxmesh = max(cabin, key=lambda o: o.vert_count)
    assert cap <= 70000 and cap+ext_count <= 300000 and maxmesh.vert_count <= 60000, f"予算超過 {cap}, {ext_count}, {maxmesh.vert_count}"
    eye = eye_measurements(cabin, car, bpy.data.objects["DRIVER_EYE"].matrix_world.translation)
    from driver_fit import fit_report
    fit = fit_report(cabin, car)
    measured = distance_worker(cabin, car)
    escape = lambda name: name.replace("|", "\\|")
    rows = []
    for group, (d, a, b) in zip(GROUPS, measured):
        assert d > .0000001, f"面接触: {cabin[a].name} × {car[b].name} ({d} m)"
        rows.append(f"| {group} | {d*1000:.3f} | `{escape(cabin[a].name)}` | `{escape(car[b].name)}` |")
    img = "、".join(f"`{i}`" for i in images) if images else "参照画像なし"
    return (fit + f"\n\n## 外装とのすき間\n\n静止姿勢で運転席 {len(cabin)} メッシュと外装 {len(car)} メッシュを検査した。"
            "評価済みポリゴンをワールド座標で三角形にして面交差を調べ、さらに連結面ごとに閉殻への完全内包を検査した。どちらも0組。"
            "下表は各区分の全三角形について、頂点と面、辺と辺の距離を調べた最短値。包囲箱の距離は探索範囲を絞るために用いた。\n\n"
            "| 外装の区分 | 最短距離 (mm) | 運転席の部品 | 外装の部品 |\n|---|---:|---|---|\n" +
            "\n".join(rows) + "\n\n## 目の高さと前方視界\n\n" + eye +
            f"\n\n## メッシュと材質\n\n運転席 **{cap:,} 三角形**、外装 {ext_count:,} 三角形、合計 **{cap+ext_count:,} 三角形**。"
            f"閉じた連結面 {closed_shells:,} 組の巻き順と符号付き体積を検査し、内向きの閉殻は0組。"
            f"境界が開いた連結面は {open_shells:,} 組。最大は `{maxmesh.name}` の {maxmesh.vert_count:,} 頂点。材質 {mats} 種はすべて `interior_` で始まる。"
            f"材質が参照するパック画像は {len(images)} 枚（{img}）。\n")


def measure():
    from numba import njit

    def tree(tri):
        """中点中央値で分割。各節点の境界には三角形の全頂点を含める。"""
        order = np.arange(len(tri), dtype=np.int64)
        bottom, top = tri.min(axis=1), tri.max(axis=1)
        centres = (bottom+top) * .5
        bounds, meta = [], []
        def split(start, end):
            ids = order[start:end]
            lo = bottom[ids].min(axis=0)
            hi = top[ids].max(axis=0)
            idx = len(bounds)
            bounds.append(np.concatenate((lo, hi)))
            meta.append([start, end, -1, -1])
            if end-start > 8:
                k = np.ptp(centres[ids], axis=0).argmax()
                half = (end-start)//2
                order[start:end] = ids[np.argpartition(centres[ids, k], half)]
                meta[idx][2] = split(start, start+half)
                meta[idx][3] = split(start+half, end)
            return idx
        split(0, len(order))
        return np.asarray(bounds), np.asarray(meta), order, np.ascontiguousarray(tri[order])

    @njit
    def point_edge(p, a, b):
        edge = b-a
        t = min(1., max(0., np.dot(p-a, edge) / max(1.e-30, np.dot(edge, edge))))
        d = (p-a) - t*edge
        return np.dot(d, d)

    @njit
    def point_tri(p, t):
        a, b, c = t[0], t[1], t[2]
        e, f, delta = b-a, c-a, p-a
        n = np.cross(e, f)
        nn = np.dot(n, n)
        if nn > 1e-32:
            # Barycentric numerators for projection onto the triangle plane.
            s = np.dot(np.cross(delta, f), n)
            u = np.dot(np.cross(e, delta), n)
            if s >= 0. and u >= 0. and s+u <= nn:
                d = np.dot(delta, n)
                return d*d / nn
        return min(point_edge(p, a, b), point_edge(p, b, c), point_edge(p, c, a))

    @njit
    def tri_distance(a, b):
        # 頂点 — 三角形に端点を含む。残る候補は両線分の内部点どうし。
        best = 1e60
        for i in range(3):
            best = min(best, point_tri(a[i], b), point_tri(b[i], a))
        for i in range(3):
            u = a[(i+1)%3]-a[i]
            for j in range(3):
                v = b[(j+1)%3]-b[j]
                n = np.cross(u, v)
                denom = np.dot(n, n)
                if denom < 1e-32:
                    continue
                w = b[j] - a[i]
                s = np.dot(np.cross(w, v), n)
                t = np.dot(np.cross(w, u), n)
                if 0 < s < denom and 0 < t < denom:
                    d = np.dot(w, n)
                    best = min(best, d*d/denom)
        return best

    @njit
    def box_d2(a, b):
        result = 0.
        for k in range(3):
            gap = max(0., a[k]-b[3+k], b[k]-a[3+k])
            result += gap*gap
        return result

    @njit
    def visit(aa, am, at, ba, bm, bt):
        best = 1e60
        hit_a, hit_b = 0, 0
        # 深さ優先で最短候補に先に降り、その距離以上の節点対を飛ばす。
        stack = [(0, 0)]
        while stack:
            i, j = stack.pop()
            if box_d2(aa[i], ba[j]) >= best:
                continue
            if am[i, 2] == -1 and bm[j, 2] == -1:
                for p in range(am[i,0], am[i,1]):
                    for q in range(bm[j,0], bm[j,1]):
                        # 特に長いパネルで、離れた葉内の三角形を除く。
                        lower = 0.
                        for k in range(3):
                            al = min(at[p,0,k], at[p,1,k], at[p,2,k])
                            ah = max(at[p,0,k], at[p,1,k], at[p,2,k])
                            bl = min(bt[q,0,k], bt[q,1,k], bt[q,2,k])
                            bh = max(bt[q,0,k], bt[q,1,k], bt[q,2,k])
                            gap = max(0., al-bh, bl-ah)
                            lower += gap*gap
                        if lower >= best:
                            continue
                        d = tri_distance(at[p], bt[q])
                        if d < best:
                            best, hit_a, hit_b = d, p, q
                continue
            extent_a = np.max(aa[i,3:]-aa[i,:3])
            extent_b = np.max(ba[j,3:]-ba[j,:3])
            if bm[j,2] == -1 or (am[i,2] != -1 and extent_a >= extent_b):
                first = (am[i,2], j)
                second = (am[i,3], j)
            else:
                first = (i, bm[j,2])
                second = (i, bm[j,3])
            d1 = box_d2(aa[first[0]], ba[first[1]])
            d2 = box_d2(aa[second[0]], ba[second[1]])
            if d1 < d2:
                stack.append(second)
                stack.append(first)
            else:
                stack.append(first)
                stack.append(second)
        return best**.5, hit_a, hit_b

    arrays = np.load(io.BytesIO(sys.stdin.buffer.read()), allow_pickle=False)
    a, m, ids, triangles = tree(arrays["cab"])
    results = []
    for i in range((len(arrays.files)-2)//2):
        bounds, meta, ix, tri = tree(arrays[f"g{i}"])
        d, u, v = visit(a, m, triangles, bounds, meta, tri)
        results.append([d, int(arrays["cab_ids"][ids[u]]), int(arrays[f"i{i}"][ix[v]])])
    sys.stdout.write(json.dumps(results))


if __name__ == "__main__" and "--measure" in sys.argv:
    measure()
