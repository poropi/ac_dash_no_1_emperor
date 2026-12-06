# blender -b --python blender/m1_collider.py -- --out blender/m1_collider.blend
import bpy, sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools"))
import spec

argv = sys.argv[sys.argv.index("--") + 1:]
OUT = argv[argv.index("--out") + 1]
S = spec.load()
CLR, H, W, L = S["ground_clearance"], 0.60, 0.90, S["length"]   # 箱: 全長 2.80・幅 0.90・高さ 0.60（m1_box_buggy.py と同じ）

bpy.ops.wm.read_factory_settings(use_empty=True)
root = bpy.data.objects.new("ROOT", None)
bpy.context.scene.collection.objects.link(root)
root["kn5_name"] = "dash_emperor"
bpy.ops.mesh.primitive_cube_add(size=1.0)
o = bpy.context.active_object
o.name = "COLLIDER_BODY"
o.dimensions = (W, L, H)
bpy.ops.object.transform_apply(scale=True)
# AC は root -> mesh の 2 階層だと initPhysics で落ちる。動く車と同じ root -> dummy -> mesh にする
body = bpy.data.objects.new("COLLIDER_BODY_DUMMY", None)
bpy.context.scene.collection.objects.link(body)
body.parent = root
body["kn5_name"] = "COLLIDER_BODY"
o.parent = body
o.location = (0, 0, CLR + H / 2)
o["kn5_name"] = "COLLIDER_BODY"; o["kn5_material"] = "trim_black"
m = bpy.data.materials.new("trim_black"); o.data.materials.append(m)
bpy.ops.wm.save_as_mainfile(filepath=OUT)
