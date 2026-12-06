"""撮影設備は運転席を保存した後の作業シーン内だけで作る。"""
from pathlib import Path
import math
import subprocess
import sys


def compare(reference, rendering, output):
    from PIL import Image, ImageDraw, ImageFont

    panel = (790, 527)
    margin = 5
    header = 38
    sheet = Image.new("RGB", (panel[0] * 2 + margin * 3, panel[1] + header + margin), "#202426")
    draw = ImageDraw.Draw(sheet)
    font = ImageFont.truetype(str(Path(__file__).with_name("fonts") / "BarlowSemiCondensed-Medium.ttf"), 22)
    labels = [Path(reference).name, "DRIVER_EYE"]
    for i, (source, label) in enumerate(zip((reference, rendering), labels)):
        with Image.open(source) as im:
            x = margin + i * (panel[0] + margin)
            sheet.paste(im.convert("RGB").resize(panel, Image.Resampling.LANCZOS), (x, header))
            draw.text((x + 9, 5), label, font=font, fill="#f2f2ee")
    sheet.save(output)


if __name__ == "__main__" and "--compose" in sys.argv:
    compare(*sys.argv[-3:])
    sys.exit(0)


import bpy
from mathutils import Matrix, Vector


def link_exterior(scene, path):
    if "ROOT" in scene.objects:
        return
    with bpy.data.libraries.load(str(path), link=True) as (library, loaded):
        loaded.objects = list(library.objects)
    exterior = bpy.data.collections.new("撮影時の外装")
    scene.collection.children.link(exterior)
    for ob in loaded.objects:
        if ob.type in {"MESH", "EMPTY"} and not ob.get("photography_only"):
            exterior.objects.link(ob)


def paint(name, rgb, roughness=.64, metal=0):
    mat = bpy.data.materials.new("Photo • " + name)
    mat.use_nodes = True
    bs = mat.node_tree.nodes.get("Principled BSDF")
    bs.inputs["Base Color"].default_value = (*rgb, 1)
    bs.inputs["Metallic"].default_value = metal
    bs.inputs["Roughness"].default_value = roughness
    return mat, bs


def box(name, pos, dims, material):
    x, y, z = pos
    a, b, c = (d / 2 for d in dims)
    verts = [(x + u*a, y + v*b, z + w*c) for w in (-1, 1) for v in (-1, 1) for u in (-1, 1)]
    faces = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(verts, [], faces)
    mesh.materials.append(material)
    ob = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(ob)
    return ob


def aggregate_material():
    mat, bs = paint("砕石", (.19, .165, .14), .92)
    tree = mat.node_tree
    coord = tree.nodes.new("ShaderNodeTexCoord").outputs["Object"]
    pebble = tree.nodes.new("ShaderNodeTexVoronoi")
    pebble.voronoi_dimensions = "3D"
    pebble.feature = "DISTANCE_TO_EDGE"
    pebble.inputs["Scale"].default_value = 115
    tree.links.new(coord, pebble.inputs["Vector"])
    grain = tree.nodes.new("ShaderNodeTexNoise")
    grain.inputs["Scale"].default_value = 157
    grain.inputs["Detail"].default_value = 2.2
    tree.links.new(coord, grain.inputs["Vector"])
    region = tree.nodes.new("ShaderNodeTexNoise")
    region.inputs["Scale"].default_value = .75
    region.inputs["Detail"].default_value = 4
    tree.links.new(coord, region.inputs["Vector"])
    mix = tree.nodes.new("ShaderNodeMixRGB")
    mix.inputs[0].default_value = .37
    tree.links.new(grain.outputs["Fac"], mix.inputs[1])
    tree.links.new(region.outputs["Fac"], mix.inputs[2])
    ramp = tree.nodes.new("ShaderNodeValToRGB")
    for entry, pos, color in zip(ramp.color_ramp.elements, (.27, .75), ((.077, .071, .060), (.43, .37, .295))):
        entry.position, entry.color = pos, (*color, 1)
    tree.links.new(mix.outputs[0], ramp.inputs[0])
    tree.links.new(ramp.outputs[0], bs.inputs["Base Color"])
    bump = tree.nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = .33
    bump.inputs["Distance"].default_value = .0028
    tree.links.new(pebble.outputs["Distance"], bump.inputs["Height"])
    tree.links.new(bump.outputs["Normal"], bs.inputs["Normal"])
    return mat


def corrugated(name, color, direction, frequency):
    mat, bs = paint(name, color, .68, .22)
    tree = mat.node_tree
    wave = tree.nodes.new("ShaderNodeTexWave")
    wave.bands_direction = direction
    wave.inputs["Scale"].default_value = frequency
    tree.links.new(tree.nodes.new("ShaderNodeTexCoord").outputs["Object"], wave.inputs["Vector"])
    ramp = tree.nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].color = (*[v * .82 for v in color], 1)
    ramp.color_ramp.elements[1].color = (*color, 1)
    tree.links.new(wave.outputs[0], ramp.inputs[0])
    tree.links.new(ramp.outputs[0], bs.inputs["Base Color"])
    bump = tree.nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = .55
    bump.inputs["Distance"].default_value = .014
    tree.links.new(wave.outputs[0], bump.inputs["Height"])
    tree.links.new(bump.outputs["Normal"], bs.inputs["Normal"])
    return mat


def set_yard(scene):
    gravel = aggregate_material()
    box("写真用・砂利の路面", (0, 0, -.052), (160, 160, .1), gravel)
    wall = corrugated("波板", (.38, .39, .38), "X", 5.6)
    shutter = corrugated("シャッター", (.42, .42, .40), "Z", 7)
    trim, _ = paint("トタン端部", (.18, .19, .18), .54, .38)
    concrete, _ = paint("コンクリート", (.26, .255, .235), .96)
    guard, _ = paint("亜鉛メッキ", (.41, .425, .41), .51, .57)
    # 正面のガレージは路肩に置き、右側は奥まで通り抜けられる。
    box("写真用・整備庫", (-8.8, 13, 1.95), (14, 5.2, 3.90), wall)
    box("整備庫の軒", (-8.8, 13, 3.96), (14.4, 5.6, .16), trim)
    box("整備庫の巾木", (-8.8, 10.365, .093), (14.04, .1, .19), concrete)
    for x, w in [(-10.3, 3.0), (-5.45, 3.4)]:
        box("シャッター見切り", (x, 10.33, 1.61), (w+.17, .18, 3.22), trim)
        box("巻き上げ扉", (x, 10.225, 1.56), (w, .045, 3.12), shutter)
        box("シャッター水切り", (x, 10.18, .035), (w, .075, .058), trim)
    box("路肩防護柵・上段", (12.8, 12, .57), (19.5, .12, .105), guard)
    box("路肩防護柵・下段", (12.8, 12, .45), (19.5, .14, .06), guard)
    for x in range(4, 23, 2):
        box("防護柵支柱", (x, 12.08, .29), (.09, .10, .58), trim)
    # ピットを囲む整備棟と車止め。外観写真の背景に距離の分かる物を置く。
    box("北棟の側壁", (13.8, -4.4, 2.03), (4.6, 13, 4.06), wall)
    box("北棟の軒", (13.8, -4.4, 4.11), (4.9, 13.35, .13), trim)
    for y in [-7, -3.5, 0]:
        box("北棟の扉枠", (11.46, y, 1.52), (.13, 2.86, 3.04), trim)
        box("北棟の扉", (11.37, y, 1.47), (.06, 2.70, 2.94), shutter)
    box("南棟の整備庫", (4.4, -12.4, 1.85), (11.4, 5.4, 3.7), wall)
    box("南棟の軒", (4.4, -12.4, 3.74), (11.7, 5.7, .13), trim)
    for x in [2.8, 6.4]:
        box("南棟の扉枠", (x, -9.65, 1.58), (3.12, .12, 3.16), trim)
        box("南棟の扉", (x, -9.56, 1.53), (2.94, .06, 3.06), shutter)
    scene.world = bpy.data.worlds.new("Forest daylight")
    scene.world.use_nodes = True
    tree = scene.world.node_tree
    bg = tree.nodes.get("Background")
    hdr = Path(bpy.utils.resource_path("SYSTEM")) / "datafiles/studiolights/world/forest.exr"
    if not hdr.exists():
        hdr = next(Path(bpy.app.binary_path).resolve().parents[1].glob("Resources/*/datafiles/studiolights/world/forest.exr"))
    env = tree.nodes.new("ShaderNodeTexEnvironment")
    env.image = bpy.data.images.load(str(hdr), check_existing=True)
    tree.links.new(env.outputs["Color"], bg.inputs["Color"])
    bg.inputs["Strength"].default_value = .45
    sun = bpy.data.lights.new("写真用・午後の日光", "SUN")
    sun.energy, sun.angle = 2.7, math.radians(12)
    sun.color = (1.0, .934, .83)
    ob = bpy.data.objects.new(sun.name, sun)
    scene.collection.objects.link(ob)
    ob.rotation_euler = Vector((.85, -.32, -1)).to_track_quat("-Z", "Y").to_euler()


def fill_light(scene, name, location, target, energy, size, color=(1, 1, 1)):
    light = bpy.data.lights.new(name, "AREA")
    light.energy, light.size, light.color = energy, size, color
    light.shape = "DISK"
    light.specular_factor = .035
    obj = bpy.data.objects.new(name, light)
    scene.collection.objects.link(obj)
    obj.location = location
    obj.rotation_euler = (Vector(target) - obj.location).to_track_quat("-Z", "Y").to_euler()
    return obj


DRIVER_LENS_MM = 14.0  # Horizontal 36 mm sensor, framed from the helmet eye marker.


def render_views(out, exterior_path, eye, *, resolution_percentage=100, samples=64):
    """保存済み車内に外装をリンクして3方向を撮影し、左右比較を作成。"""
    scene = bpy.context.scene
    link_exterior(scene, exterior_path)
    set_yard(scene)
    fill_light(scene, "車内・窓からの回り光", (-.15, -.30, .95), (0, .50, .50), 3.0, .38, (1, .97, .94))
    fill_light(scene, "車内・肩ベルトの反射光", (.07, .29, .95), (0, -.36, .64), 3.0, .34)
    fill_light(scene, "車両・空からの回り光", (-2, 3, 4), (0, 0, .5), 210, 4, (.93, .96, 1))
    scene.render.engine = "BLENDER_EEVEE"
    scene.eevee.taa_render_samples = samples
    scene.render.resolution_x, scene.render.resolution_y = 1536, 1024
    scene.render.resolution_percentage = resolution_percentage
    scene.render.pixel_aspect_x = scene.render.pixel_aspect_y = 1
    scene.render.film_transparent = False
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"
    scene.render.image_settings.color_depth = "8"
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.exposure = .0
    scene.view_settings.look = "AgX - Medium High Contrast"
    props = bpy.data.cameras.new("運転者の両眼中央")
    props.sensor_fit, props.sensor_width, props.lens = "HORIZONTAL", 36, DRIVER_LENS_MM
    props.clip_start = .012
    camera = bpy.data.objects.new(props.name, props)
    scene.collection.objects.link(camera)
    bpy.context.view_layer.update()
    camera.location = eye.matrix_world.translation.copy()
    wheel = scene.objects.get("STEER_HR")
    aim = wheel.matrix_world.translation if wheel else Vector((0, .2, .65))
    camera.rotation_euler = (aim - camera.location).to_track_quat("-Z", "Y").to_euler()
    compare_dir = out / "compare"
    compare_dir.mkdir(parents=True, exist_ok=True)

    def expose(path):
        scene.camera = camera
        scene.render.filepath = str(path.resolve())
        bpy.ops.render.render(write_still=True)

    cockpit_image = compare_dir / "driver_eye.png"
    expose(cockpit_image)
    # 既存外装と同じ焦点距離・位置を使い、キャノピー越しの着座位置を比較できる。
    import json
    presets = json.loads((exterior_path.parent / "scripts/cameras_01.json").read_text())
    for view in ("front34_left", "side_left"):
        camera.matrix_world = Matrix(presets[view]["matrix"])
        props.lens = presets[view]["lens"]
        props.dof.use_dof = True
        props.dof.aperture_fstop = 11
        props.dof.focus_distance = (camera.matrix_world.translation - Vector((0, .1, .67))).length
        expose(out / ("render_" + view + ".png"))
    reference = exterior_path.parents[2] / "refs/concept/cockpit.png"
    subprocess.run(["/usr/bin/python3", "-B", str(Path(__file__).resolve()), "--compose",
                    str(reference), str(cockpit_image), str(compare_dir / "cockpit_side_by_side.png")], check=True)
