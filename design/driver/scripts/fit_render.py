"""納品用の運転手を読み戻して静止着座姿勢を測定・撮影する。作業シーンは保存しない。"""
import json
import math
from pathlib import Path
import sys

sys.dont_write_bytecode = True

import bpy
import numpy as np
from mathutils import Vector, Matrix
import bmesh
import shutil
import subprocess

DRIVER = Path(__file__).resolve().parents[1]
COCKPIT = DRIVER.parent / "cockpit"
EXTERIOR = DRIVER.parent / "exterior"
RENDERS = DRIVER / "renders"
sys.path[:0] = [str(DRIVER / "scripts"),str(COCKPIT / "scripts")]
from clearance import Surface, link_vehicle, eye_measurements, inspect_winding, rig_and_materials
from photography import fill_light, set_yard

RIG = "DRIVER:DRIVER"
MESHES = ("DRIVER:BODY", "DRIVER:GLOVES", "DRIVER:HELMET", "DRIVER:VISOR")


def xyz(vector):
    return [round(float(value), 7) for value in vector]


MAIN_COCKPIT = COCKPIT / "dash_emperor_cockpit.blend"
CLOSE_REACH = COCKPIT / "variants" / "close_reach" / MAIN_COCKPIT.name


def setup(cockpit_file=MAIN_COCKPIT):
    bpy.ops.wm.open_mainfile(filepath=str(DRIVER / "dash_emperor_driver.blend"))
    scene = bpy.context.scene
    scene.frame_set(2)
    character = [scene.objects[name] for name in (RIG,) + MESHES]
    # 保存用ファイルに撮影機材を含む場合も、新しい照明条件を重ねない。
    for obj in list(scene.objects):
        if obj not in character:
            obj.hide_render = True
    cockpit = link_vehicle(Path(cockpit_file).resolve())
    exterior = link_vehicle(EXTERIOR / "dash_emperor_exterior.blend")
    cockpit_by_name = {o.name: o for o in cockpit}
    rig = scene.objects[RIG]
    from controls import PEDAL_FACES
    from seated_pose import pose_character
    hub = cockpit_by_name["STEER_HR"].matrix_world
    eye = pose_character(rig, hub.translation, hub.to_quaternion() @ Vector((0,0,1)),
                         PEDAL_FACES, cockpit_by_name['DRIVER_HIP'].matrix_world.translation)
    assert (eye-cockpit_by_name['DRIVER_EYE'].matrix_world.translation).length < .00001
    return scene, cockpit_by_name, exterior


def wheel_measurement(objects):
    hub = objects["STEER_HR"]
    rim = next(o for o in hub.children_recursive if o.name == "Handwheel | hide grip")
    transform = hub.matrix_world.inverted() @ rim.matrix_world
    verts = np.array([transform @ v.co for v in rim.data.vertices])
    # X 軸と交わる9時・3時の断面リングで、内周と外周の中点を測る。
    sections = {}
    for side, sign in (("L", -1), ("R", 1)):
        section = verts[(abs(verts[:, 1]) < .000001) & (sign * verts[:, 0] > 0)]
        lo, hi = section.min(axis=0), section.max(axis=0)
        center = hub.matrix_world @ Vector((lo + hi) / 2)
        sections[side] = {"world": xyz(center), "radial_width_mm": round(float(hi[0] - lo[0]) * 1000, 4),
                          "axial_width_mm": round(float(hi[2] - lo[2]) * 1000, 4)}
    return {"hub": xyz(hub.matrix_world.translation),
            "axis": xyz(hub.matrix_world.to_quaternion() @ Vector((0, 0, 1))),
            "sections": sections}


def toe_box_side_clearance(body, walls):
    """足元側壁の内面を車体中心から左右に射影し、側壁を越える頂点の範囲を測る。"""
    result = {}
    for side, sign in (("L", -1), ("R", 1)):
        samples = []
        for p in body.points:
            if p[0] * sign < 0 or not walls.lo[1] <= p[1] <= walls.hi[1]:
                continue
            hit, _, _, _ = walls.bvh.ray_cast((0, p[1], p[2]), (sign, 0, 0))
            if hit is not None:
                samples.append(((p[0] - hit.x) * sign, p))
        depth = max((d for d, _ in samples), default=0.)
        inside = np.array([p for d, p in samples if d > 0])
        result[side] = {"outside_mm": round(1000 * max(0., depth), 3)}
        if len(inside):
            result[side]["min_world"] = xyz(inside.min(axis=0))
            result[side]["max_world"] = xyz(inside.max(axis=0))
    return result


def audit(cockpit, exterior, output=None):
    from controls import PEDAL_FACES
    from real_clearance import measure
    results = measure(cockpit, exterior)
    rig = bpy.data.objects[RIG]
    results["bone_heads_world"] = {b.name: xyz(rig.matrix_world @ b.head) for b in rig.pose.bones}
    markers = ("DRIVER_HIP","DRIVER_EYE","SEAT_H_POINT","STEER_HR","ARROW_RPM","ARROW_OIL","ARROW_TEMP","ARROW_FUEL")
    results["markers"] = {n: xyz(cockpit[n].matrix_world.translation) for n in markers}
    results["pedal_centres"] = {n: xyz(p) for n,p,_,_ in PEDAL_FACES}
    results["wheel"] = wheel_measurement(cockpit)
    deps = bpy.context.evaluated_depsgraph_get()
    cab = [Surface(o,deps) for o in cockpit.values() if o.type=="MESH"]
    car = [Surface(o,deps) for o in exterior if o.type=="MESH"]
    body = Surface(bpy.data.objects[MESHES[0]],deps)
    by_name = {o.name:o for o in cab}
    results["toe_box_sides"] = toe_box_side_clearance(body,by_name["Footwell | toe box sides"])
    results["materials"],results["packed_images"] = rig_and_materials(cockpit.values())
    results["winding_closed_open"] = inspect_winding(cab)
    eye = cockpit["DRIVER_EYE"].matrix_world.translation
    results["sight_lines"] = eye_measurements(cab+[body,Surface(bpy.data.objects[MESHES[1]],deps)],car,eye)
    from driver_view import inspect
    results["eye_visibility"] = inspect(eye,cockpit["STEER_HR"].matrix_world,cab,body,Surface(bpy.data.objects[MESHES[1]],deps))
    visor = Surface(bpy.data.objects[MESHES[-1]],deps)
    visor_hit = visor.bvh.ray_cast(eye,Vector((0,1,0)))
    results["eye_forward_to_visor_mm"] = round(visor_hit[3]*1000,3)
    hub_position=cockpit["STEER_HR"].matrix_world.translation
    wheel_names={ob.name for ob in cockpit["STEER_HR"].children_recursive}
    swept_radius=max(np.linalg.norm(part.points-np.array(hub_position),axis=1).max()
                     for part in cab if part.name in wheel_names)
    exterior_radius,nearest_ext=min((part.bvh.find_nearest(hub_position)[3],part.name) for part in car)
    results["swept_wheel_exterior_sphere_mm"]={
        "radius":round(1000*swept_radius,3),"nearest_part":nearest_ext,
        "clearance_lower_bound":round(1000*(exterior_radius-swept_radius),3)}
    centre=cockpit["SEAT_H_POINT"].matrix_world.translation
    results["h_to_pedals_m"]={n:round((Vector(p)-centre).length,5) for n,p,_,_ in PEDAL_FACES}
    hub=cockpit["STEER_HR"].matrix_world.translation
    results["shoulder_to_hub_m"] = round((hub-Vector(results["bone_heads_world"]["DRIVER:RIG_Arm_R"])).length,5)
    results["contacts"] = results["cockpit_contacts"]+results["exterior_contacts"]
    path = Path(output) if output else RENDERS / "fit_measurements.json"
    path.write_text(json.dumps(results,indent=2,ensure_ascii=False)+"\n")
    print("着座計測",path,"交差",len(results["contacts"]),flush=True)
    return results


def photograph(scene, cockpit, cockpit_file=MAIN_COCKPIT):
    cockpit_file = Path(cockpit_file).resolve()
    main = cockpit_file == MAIN_COCKPIT
    compare_dir = cockpit_file.parent / "compare"
    compare_dir.mkdir(parents=True, exist_ok=True)
    set_yard(scene)
    fill_light(scene, "運転席の拡散光", (0, -.20, 1.0), (0, .5, .50), 4, .42)
    fill_light(scene, "ヘルメット・窓側の反射光", (-.23, .10, .98), (0, -.24, .78), 6, .45)
    fill_light(scene, "左前からの窓光", (-2, 2, 3), (0, 0, .6), 160, 3)
    scene.render.engine = "BLENDER_EEVEE"
    scene.eevee.taa_render_samples = 32
    scene.render.resolution_x, scene.render.resolution_y = 1200, 800
    scene.render.resolution_percentage = 100
    scene.render.pixel_aspect_x = scene.render.pixel_aspect_y = 1
    scene.render.film_transparent = False
    scene.render.use_border = False
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"
    scene.render.image_settings.color_depth = "8"
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    scene.view_settings.exposure = 0
    props = bpy.data.cameras.new("着座確認")
    props.sensor_fit, props.sensor_width, props.clip_start = "HORIZONTAL", 36, .008
    camera = bpy.data.objects.new(props.name, props)
    scene.collection.objects.link(camera)
    scene.camera = camera

    def expose(path, position, target, lens):
        camera.location = position
        camera.rotation_euler = (Vector(target) - camera.location).to_track_quat("-Z", "Y").to_euler()
        props.lens = lens
        scene.render.filepath = str(path)
        bpy.ops.render.render(write_still=True)

    body = scene.objects["DRIVER:BODY"]
    original = body.data
    eye_mesh = original.copy()
    bm = bmesh.new()
    bm.from_mesh(eye_mesh)
    neck = [f for f in bm.faces if eye_mesh.materials[f.material_index].name.startswith("driver_neck")]
    assert neck, "運転席視点用に消す首の材質が見つからない"
    bmesh.ops.delete(bm, geom=neck, context="FACES")
    bm.to_mesh(eye_mesh)
    bm.free()
    body.data = eye_mesh
    head = [scene.objects[name] for name in MESHES[-2:]]
    for obj in head:
        obj.hide_render = True
    eye_path = RENDERS / "fit_eye.png" if main else compare_dir / "driver_eye.png"
    eye = cockpit["DRIVER_EYE"].matrix_world.translation
    direction = Vector((0, 1, -math.tan(math.radians(34.5))))
    expose(eye_path, eye, eye + direction, 16)
    body.data = original
    bpy.data.meshes.remove(eye_mesh)
    for obj in head:
        obj.hide_render = False
    if main:
        shutil.copyfile(eye_path, compare_dir / "driver_eye.png")
    subprocess.run(["/usr/bin/python3", "-B", str(COCKPIT / "scripts/photography.py"), "--compose",
                    str(COCKPIT.parents[1] / "refs/concept/cockpit.png"), str(eye_path),
                    str(compare_dir / "cockpit_side_by_side.png")], check=True)
    if not main:
        return

    expose(RENDERS / "fit_side_left.png", (-3.7, -.01, 1.12), (0, .01, .92), 64)
    expose(RENDERS / "fit_front34_left.png", (-2.72, 3.64, 1.99), (0, -.05, .99), 66)
    # 依頼04の外装撮影と同じ原点・カメラ変換。プリセットは拡大前の座標。
    presets = json.loads((EXTERIOR / "scripts/cameras_01.json").read_text())
    for view in ("front34_left", "side_left"):
        camera.matrix_world = Matrix(presets[view]["matrix"])
        camera.location *= 1.30
        props.lens = presets[view]["lens"]
        scene.render.filepath = str(COCKPIT / ("render_" + view + ".png"))
        bpy.ops.render.render(write_still=True)


def run(*, measure=True, render=True, cockpit_file=MAIN_COCKPIT):
    cockpit_file = Path(cockpit_file).resolve()
    scene, cockpit, exterior = setup(cockpit_file)
    if measure:
        main = cockpit_file == MAIN_COCKPIT
        folder = RENDERS if main else cockpit_file.parent
        folder.mkdir(parents=True, exist_ok=True)
        audit(cockpit, exterior, folder / "fit_measurements.json")
    if render:
        photograph(scene, cockpit, cockpit_file)


if __name__ == "__main__":
    args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    run(measure="--render-only" not in args, render="--measure-only" not in args,
        cockpit_file=CLOSE_REACH if "--close-reach" in args else MAIN_COCKPIT)
