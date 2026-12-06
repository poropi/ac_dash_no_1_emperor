# blender -b <prepared.blend> --python blender/collider_from_exterior.py -- --out X.blend
# 外装（tools/prepare_blend.py で整えた .blend）から当たり判定（collider.kn5 の元）を作る。
# 車体（ROOT の直下のメッシュ。車輪・SUSP_・足まわりの動く部品は除く）の全頂点の凸包を、Decimate で TRIS 三角形前後に減らす。
# 形は m1_collider.py と同じ root -> dummy -> mesh（AC は root -> mesh の 2 階層だと initPhysics で落ちる）。
# 物理の床の当たり（data/colliders.ini）は physics.py のまま（M1 と同じ）。
import bpy, bmesh, sys, os
import numpy as np

argv = sys.argv[sys.argv.index("--") + 1:]
OUT = argv[argv.index("--out") + 1]
TRIS = 150
GRID = 0.005            # 凸包の前に 5 mm の格子で頂点を間引く（凸包の形はほぼ変わらない）

root = bpy.data.objects.get("ROOT")
if root is None:
    raise SystemExit("ROOT がありません")
body = [o for o in root.children if o.type == "MESH"]
if not body:
    raise SystemExit("ROOT の直下にメッシュが無い")
dg = bpy.context.evaluated_depsgraph_get()
pts = []
for o in body:
    eo = o.evaluated_get(dg); me = eo.to_mesh()
    P = np.empty(len(me.vertices) * 3); me.vertices.foreach_get("co", P); P = P.reshape(-1, 3)
    M = np.array(o.matrix_world)
    pts.append((np.c_[P, np.ones(len(P))] @ M.T)[:, :3]); eo.to_mesh_clear()
P = np.unique(np.round(np.vstack(pts) / GRID).astype("i8"), axis=0) * GRID

# 外装を全部消して、当たり判定だけの場面にする
for o in list(bpy.data.objects):
    bpy.data.objects.remove(o)
bm = bmesh.new()
for p in P:
    bm.verts.new(p.tolist())
bmesh.ops.convex_hull(bm, input=bm.verts[:], use_existing_faces=False)
bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
bmesh.ops.triangulate(bm, faces=bm.faces[:])
me = bpy.data.meshes.new("COLLIDER_BODY"); bm.to_mesh(me); bm.free()
ob = bpy.data.objects.new("COLLIDER_BODY", me)
bpy.context.scene.collection.objects.link(ob)
hull = len(me.polygons)
m = ob.modifiers.new("d", "DECIMATE"); m.decimate_type = "COLLAPSE"; m.use_collapse_triangulate = True
ratio = TRIS / hull
for _ in range(12):
    m.ratio = min(ratio, 1.0)
    bpy.context.view_layer.update()
    n = len(ob.evaluated_get(bpy.context.evaluated_depsgraph_get()).data.polygons)
    if abs(n - TRIS) <= 10:
        break
    ratio *= TRIS / max(n, 1)
new = bpy.data.meshes.new_from_object(ob.evaluated_get(bpy.context.evaluated_depsgraph_get()))
ob.modifiers.clear(); ob.data = new
bm = bmesh.new(); bm.from_mesh(new)
bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])       # 外向きにそろえる
bm.to_mesh(new); bm.free()
new.uv_layers.new(name="UVMap")
mat = bpy.data.materials.get("trim_black") or bpy.data.materials.new("trim_black")
new.materials.append(mat)
print("collider: hull %d -> %d tris" % (hull, len(new.polygons)))

car = bpy.data.objects.new("ROOT", None); bpy.context.scene.collection.objects.link(car)
car["kn5_name"] = "dash_emperor"
dummy = bpy.data.objects.new("COLLIDER_BODY_DUMMY", None); bpy.context.scene.collection.objects.link(dummy)
dummy.parent = car; dummy["kn5_name"] = "COLLIDER_BODY"
ob.parent = dummy
ob["kn5_name"] = "COLLIDER_BODY"; ob["kn5_material"] = "trim_black"
bpy.ops.wm.save_as_mainfile(filepath=OUT)
