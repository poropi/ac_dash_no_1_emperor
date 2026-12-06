"""04b. Evaluate the deformed meshes in the caller's seated scene, in metres."""
from contextlib import contextmanager
import ctypes as ct
from pathlib import Path
import subprocess
import tempfile

import bpy
from mathutils import Vector
from mathutils.geometry import closest_point_on_tri
import numpy as np

from clearance import Surface, contains_shell, GROUPS, group_for

PERSON = ("DRIVER:BODY", "DRIVER:GLOVES", "DRIVER:HELMET", "DRIVER:VISOR")
SCRIPTS = Path(__file__).resolve().parent


class MeshDistance:
    """The C++ trees retain their own triangle arrays and original face indices."""
    def __init__(self, library):
        self.lib = ct.CDLL(str(library))
        self.lib.make_tree.argtypes = [ct.c_void_p, ct.c_int]
        self.lib.make_tree.restype = ct.c_void_p
        self.lib.free_tree.argtypes = [ct.c_void_p]
        self.lib.free_tree.restype = None
        self.lib.gap.argtypes = [ct.c_void_p, ct.c_void_p, ct.POINTER(ct.c_int)]
        self.lib.gap.restype = ct.c_double
        self.trees = []

    def tree(self, triangles):
        arr = np.ascontiguousarray(triangles, dtype=np.float64)
        assert len(arr) and arr.shape[1:] == (3, 3)
        ptr = self.lib.make_tree(arr.ctypes.data, len(arr))
        self.trees.append(ptr)
        return ptr

    def pop(self):
        self.lib.free_tree(self.trees.pop())

    def gap(self, left, right):
        ids = (ct.c_int * 2)()
        distance = self.lib.gap(left, right, ids)
        return distance * 1000, ids[0], ids[1]


@contextmanager
def measuring():
    # clang's own intermediate files also stay within the requested write boundary.
    import os
    with tempfile.TemporaryDirectory(dir=SCRIPTS.parent) as folder:
        lib = Path(folder) / "triangle_gaps.dylib"
        subprocess.run(["c++", "-O3", "-std=c++17", "-dynamiclib", str(SCRIPTS / "triangle_gaps.cpp"),
                        "-o", str(lib)], env={**os.environ, "TMPDIR": folder}, check=True)
        solver = MeshDistance(lib)
        try:
            yield solver
        finally:
            while solver.trees:
                solver.pop()


def collisions(left, right):
    rows = []
    for a in left:
        for b in right:
            if np.any(a.hi < b.lo) or np.any(b.hi < a.lo):
                continue
            hits = a.bvh.overlap(b.bvh)
            if hits:
                rows.append({"from": a.name, "part": b.name, "triangle_pairs": len(hits),
                             "kind": "面交差"})
            elif contains_shell(a.shells(), b.shells()) or contains_shell(b.shells(), a.shells()):
                rows.append({"from": a.name, "part": b.name, "kind": "閉殻内包"})
    return rows


def garment_regions(obj, body):
    # Use the original A-pose only to identify sewn panels / sole polygons.
    # Every queried triangle below uses its armature-deformed world positions.
    mesh = obj.data
    mesh.calc_loop_triangles()
    rest = np.array([v.co for v in mesh.vertices])
    dominant = []
    for v in mesh.vertices:
        group = max(v.groups, key=lambda weight: weight.weight).group
        dominant.append(obj.vertex_groups[group].name)
    arm = np.array([any(key in b for key in ("Arm", "HAND", "Clave", "Shoulder", "Nek", "Head"))
                    for b in dominant])
    boot = np.array([mesh.materials[t.material_index].name.startswith("driver_boot") for t in mesh.loop_triangles])
    lower_body = ~arm[body.indices].all(axis=1) & ~boot
    sole = boot & (rest[body.indices, 2].max(axis=1) <= .00001)
    assert lower_body.any() and sole.any()
    return lower_body, sole


def radial_envelope(triangles):
    """Conservative full-turn envelope, in (radius, axial position) space.

    On a triangle the linear interpolation of vertex radii bounds radius
    from above (convex norm). Projection onto a fixed horizontal unit vector
    bounds it from below. Both bounds share the triangle's affine axial
    coordinate. Projecting the boundary faces of the resulting closed prism
    covers every intermediate radius, including projected edge interiors.
    """
    xy = triangles[:, :, :2]
    direction = xy.mean(axis=1)
    direction /= np.maximum(1e-24, np.linalg.norm(direction, axis=1)[:,None])
    low = np.zeros_like(triangles)
    low[:, :, 0] = (xy * direction[:, None, :]).sum(axis=2)
    low[:, :, 1] = triangles[:, :, 2]
    high = low.copy()
    high[:, :, 0] = np.linalg.norm(xy, axis=2)
    # The two triangular end faces and the three rectangular side faces.
    faces = [low, high]
    for i in range(3):
        j = (i+1)%3
        faces.extend((np.stack((low[:,i],low[:,j],high[:,j]),axis=1),
                      np.stack((low[:,i],high[:,j],high[:,i]),axis=1)))
    return np.concatenate(faces)


def max_surface_gap(subject, target, tolerance=.0003):
    """Bracket max distance over every triangle, not just the belt's vertices.

    Distance to any one fixed target triangle is convex. Its maximum over a
    source triangle is bounded by the largest vertex distance to that same
    face. Refine ambiguous triangles, reusing shared sample distances.
    """
    near = {}
    target_tri = {}
    def nearest(p):
        key = tuple(p)
        if key not in near:
            _, _, face, d = target.bvh.find_nearest(p)
            near[key] = (d, face)
        return near[key]

    lower, upper = 0., 0.
    for p in subject.points:
        lower = max(lower, nearest(Vector(p))[0])
    stack = [tuple(Vector(p) for p in t) for t in subject.triangles]
    while stack:
        tri = stack.pop()
        ds = [nearest(p) for p in tri]
        lower = max(lower, *(d for d, _ in ds))
        # The nearest point to a vertex is also a valid fixed target. This
        # fallback stays finite for zero-area target faces.
        bound = min(d + max((p-tri[i]).length for p in tri)
                    for i, (d, _) in enumerate(ds))
        for face in {f for _, f in ds}:
            if face not in target_tri:
                target_tri[face] = tuple(Vector(p) for p in target.triangles[face])
            other = target_tri[face]
            bound = min(bound, max((p-closest_point_on_tri(p, *other)).length for p in tri))
        if bound <= lower+tolerance:
            upper = max(upper, bound)
        else:
            i = max(range(3), key=lambda k: (tri[k]-tri[(k+1)%3]).length_squared)
            a,b,c = tri[i],tri[(i+1)%3],tri[(i+2)%3]
            mid = (a+b)*.5
            stack.extend(((a,mid,c), (mid,b,c)))
    return {"maximum_sample_mm": float(np.floor(lower*1e6)/1000),
            "maximum_upper_mm": float(np.ceil((max(upper,lower)+1.e-7)*1e6)/1000)}


def neutral_grip(solver, glove, obj, rim):
    """Minimum finger-triangle to leather-rim-triangle distances in neutral."""
    fingers = ("Index","Middle","Ring","Pinkie","Thumb")
    by_digit = {bone: set() for bone in fingers}
    for v in obj.data.vertices:
        for group in v.groups:
            n = obj.vertex_groups[group.group].name
            for bone in fingers:
                if n.startswith("DRIVER:HAND_") and bone in n and group.weight > 0:
                    by_digit[bone].add(v.index)
    table = {}
    rim_tree = solver.tree(rim.triangles)
    for digit, indices in by_digit.items():
        mask = np.isin(glove.indices, list(indices)).any(axis=1)
        for side, sign in (("L",-1),("R",1)):
            triangles = glove.triangles[mask & ((glove.triangles[:,:,0].mean(axis=1)*sign)>0)]
            part = solver.tree(triangles)
            table[side+"_"+digit] = round(solver.gap(part, rim_tree)[0], 5)
            solver.pop()
    solver.pop()
    return table


def measure(cockpit, exterior, steering=True):
    deps = bpy.context.evaluated_depsgraph_get()
    people = [Surface(bpy.data.objects[name], deps) for name in PERSON]
    cab = [Surface(obj, deps) for obj in cockpit.values() if obj.type == "MESH"]
    car = [Surface(obj, deps) for obj in exterior if obj.type == "MESH"]
    body = people[0]
    core, sole = garment_regions(bpy.data.objects[PERSON[0]], body)
    static_hits = collisions(people, cab)
    ext_hits = collisions(people+cab, car)
    print("04b 衝突検査", len(static_hits), len(ext_hits), flush=True)
    counts = {"cockpit": len(cab), "exterior": len(car), "driver": len(people),
              "cockpit_triangles": sum(len(s.indices) for s in cab),
              "exterior_triangles": sum(len(s.indices) for s in car),
              "cockpit_max_vertices": max(s.vert_count for s in cab)}
    result = {"mesh_counts": counts, "cockpit_contacts": static_hits, "exterior_contacts": ext_hits,
              "static_clearance": {}, "seat": {}, "harness": {}, "sole_pedal_mm": {},
              "sole_tread_mm": {}, "boot_tread_mm": {}}
    with measuring() as solver:
        def group(surfaces):
            assert surfaces, "検査対象の面がありません"
            return solver.tree(np.concatenate([s.triangles for s in surfaces])), np.cumsum([len(s.triangles) for s in surfaces])

        def nearest(label, source, target):
            ta, ends_a = group(source)
            tb, ends_b = group(target)
            try:
                mm, i, j = solver.gap(ta, tb)
                pair = [source[int(np.searchsorted(ends_a, i, side="right"))].name,
                        target[int(np.searchsorted(ends_b, j, side="right"))].name]
                result["static_clearance"][label] = {"mm": round(mm, 5), "pair": pair}
                return mm
            finally:
                solver.pop()
                solver.pop()

        by_name = {s.name:s for s in cab}
        panel = [s for s in cab if s.name.startswith(("Fascia","Switches","Isolator","Rpm ","Oil ","Temp ","Fuel "))]
        from steering_survey import exact_tangent, instrument_parts
        panel = instrument_parts(cab)
        result["rim_sight"] = exact_tangent(cockpit["DRIVER_EYE"].matrix_world.translation,
            by_name["Handwheel | hide grip"], panel, car, cab, people[:2])
        enclosure = by_name["Fascia | back enclosure"]
        nearest("dashboard", people, [s for s in panel if s is not enclosure])
        nearest("enclosure", people, [enclosure])
        nearest("column", people, [s for s in cab if s.name.startswith("Column |")])
        nearest("floor_walls_pedals", [body], [s for s in cab if s.name.startswith(("Footwell","Pedal box","Clutch","Brake","Throttle"))])
        nearest("floor", [body], [s for s in cab if s.name in (
            "Footwell | aluminium pan", "Footwell | raised heel plate",
            "Footwell | stamped treads", "Footwell | heel swages")])
        walls = by_name["Footwell | toe box sides"]
        from types import SimpleNamespace
        for side, sign in (("L", -1), ("R", 1)):
            wall = walls.triangles[sign*walls.triangles[:,:,0].mean(axis=1) > 0]
            nearest("side_wall_"+side, [body], [SimpleNamespace(name=walls.name+" "+side, triangles=wall)])
        nearest("helmet_roof", people[2:], [s for s in car if s.name.startswith(("Canopy crown","Engine cowl","Formed windscreen"))])
        nearest("helmet_intake", people[2:], [s for s in car if "intake" in s.name.lower()])
        nearest("helmet_cage", people[2:], [s for s in cab+car if s.name.startswith(("Main roll cage","Chassis cross tubes","Cage |"))])
        nearest("helmet_headrest", people[2:], [by_name["Bucket | headrest cushion"]])
        nearest("cockpit_exterior", cab, car)
        nearest("driver_exterior", people, car)

        leg_tokens = ("RIG_Leg_", "RIG_Shin_", "RIG_Hill_", "RIG_Foot_")
        dressed = bpy.data.objects[PERSON[0]]
        leg_vertex=np.array([any(dressed.vertex_groups[vw.group].name.split(":")[-1].startswith(leg_tokens)
                                 and vw.weight>0 for vw in vertex.groups) for vertex in dressed.data.vertices])
        legs=SimpleNamespace(name="脚・靴",triangles=body.triangles[leg_vertex[body.indices].any(axis=1)])
        for key,prefix in [
                ("前アーム・ピボット",("Wishbone","BallPin","PivotClevis","PivotFasteners")),
                ("ダンパー・ばね",("Shock","Damper","CoilWire","PistonRod","UpperShock","LowerShock","UpperMountClevis","AdjusterAndUpperSeat","LowerSpringSeat")),
                ("タイロッド・継手",("ToeRod","LinkBearings")),("ノーズ裏面",("Bonnet","Nose chin")),
                ("前デフ",("Front drive casing",))]:
            nearest("脚と"+key,[legs],[s for s in car if s.name.startswith(prefix) and not s.name.endswith(("_LR","_RR"))])
        # Width of the constant-width tunnel from its first narrow station,
        # including new vertices on triangle edges crossing that Y plane.
        tris=legs.triangles
        cutoff=.690
        x=list(tris[:,:,0][tris[:,:,1]>=cutoff])
        for j in range(3):
            a,b=tris[:,j],tris[:,(j+1)%3]
            crossing=(a[:,1]-cutoff)*(b[:,1]-cutoff)<0
            a,b=a[crossing],b[crossing]
            weights=(cutoff-a[:,1])/(b[:,1]-a[:,1])
            x.extend(a[:,0]+(b[:,0]-a[:,0])*weights)
        result["nose_legs_abs_x_mm"]=round(max(abs(np.array(x)))*1000,4)
        footwell = [s for s in cab if s.name.startswith(("Footwell |","Pedal box","Clutch","Brake","Throttle"))]
        floor = [s for s in footwell if s.name.startswith(("Footwell | aluminium pan","Footwell | raised heel","Footwell | stamped","Footwell | heel swages"))]
        result["floor_top_m"] = float(max(by_name[n].hi[2] for n in ("Footwell | aluminium pan","Footwell | stamped treads")))
        for label, parts in {
            "前デフ": [s for s in car if s.name.startswith(("Front drive casing","Front diff output flanges"))],
            "前足まわり": [s for s in car if s.name.endswith(("_LF","_RF"))],
            "ノーズ": [s for s in car if s.name.startswith(("Bonnet","Nose chin","Front cheek infill","Scuttle bridge","Scuttle shelf"))],
        }.items():
            nearest("足元と"+label,footwell,parts)
        nearest("床と仮床",floor,[s for s in car if s.name == "INTERIOR_PLACEHOLDER"])
        nearest("床と下回り",floor,[s for s in car if s.name in ("Lower sill tubes","Chassis longerons","Chassis cross tubes","Tub underside","Front tub undertray","Front sump guard","Enclosed prop shaft","Drive shaft collars") or s.name.startswith(("Front drive casing","Front diff output flanges"))])
        for i,label in enumerate(GROUPS):
            nearest("外装・"+label,cab,[part for part in car if group_for(part.name)==i])

        for part in cab:
            hits = [r for r in static_hits if r["part"] == part.name]
            if part.name.startswith(("Bucket |", "Shoulder slot")):
                data = {"intersections": len(hits)}
                if not hits:
                    data["maximum_sink_mm"] = 0.
                else:
                    # Difference between a surface crossing and compression relative
                    # to the skin matters for thin shells. Do not infer a depth from
                    # distance to the nearest underside.
                    data["maximum_sink_mm"] = None
                result["seat"][part.name] = data
            if part.name.startswith("Harness |") and "anchor" not in part.name.lower():
                result["harness"][part.name] = {**max_surface_gap(part, body), "intersections": len(hits)}
        boot_mesh = bpy.data.objects[PERSON[0]].data
        boot = np.array([boot_mesh.materials[t.material_index].name.startswith("driver_boot")
                         for t in boot_mesh.loop_triangles])
        for name, sign in (("Clutch", -1), ("Throttle", 1)):
            plate = by_name[name+" | perforated pedal"]
            face = plate.triangles
            normal = np.cross(face[:,1]-face[:,0], face[:,2]-face[:,0])
            unit = normal / np.maximum(1.e-25, np.linalg.norm(normal, axis=1)[:,None])
            # The two broad, parallel sheet faces dominate the plate. Select
            # the one facing back/up towards the approaching shoe.
            broad = unit[np.argmax(np.linalg.norm(normal, axis=1))]
            if broad @ np.array((0., -1., 1.)) < 0:
                broad = -broad
            tread = face[(unit @ broad) > .99999]
            side = sign*body.triangles[:,:,0].mean(axis=1)>0
            a = solver.tree(body.triangles[sole & side])
            b = solver.tree(tread)
            result["sole_pedal_mm"][name] = round(solver.gap(a,b)[0], 5)
            contact = solver.tree(np.concatenate([tread, by_name[name+" | raised grips"].triangles]))
            result["sole_tread_mm"][name] = round(solver.gap(a, contact)[0], 5)
            shoe = solver.tree(body.triangles[boot & side])
            result["boot_tread_mm"][name] = round(solver.gap(shoe, contact)[0], 5)
        result["neutral_fingers_to_leather_mm"] = neutral_grip(
            solver, people[1], bpy.data.objects[PERSON[1]], by_name["Handwheel | hide grip"])
        if steering:
            from steering_survey import measure_turns
            names = {o.name for o in cockpit["STEER_HR"].children_recursive}
            result["steering"] = measure_turns(solver, cockpit["STEER_HR"],
                [s for s in cab if s.name in names], people, cab, car)
    return result
