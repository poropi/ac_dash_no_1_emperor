"""指定外装を開いた Blender 5.2 のバックグラウンドセッションで撮影する。"""
import sys
from pathlib import Path

import bpy


UI = Path(__file__).resolve().parents[1]
DESIGN = UI.parent
EXTERIOR = DESIGN / "exterior" / "dash_emperor_exterior.blend"
COCKPIT = DESIGN / "cockpit" / "dash_emperor_cockpit.blend"


def add_backdrop(scene):
    # 透明フィルムで車体と床の影だけを撮り、同じ灰色を画面の端まで敷く。
    bpy.ops.mesh.primitive_plane_add(size=200, location=(0, 0, 0))
    bpy.context.object.is_shadow_catcher = True
    scene.render.film_transparent = True
    tree = bpy.data.node_groups.new("選択画面の背景", "CompositorNodeTree")
    scene.compositing_node_group = tree
    tree.interface.new_socket(name="Image", in_out="OUTPUT", socket_type="NodeSocketColor")
    photo = tree.nodes.new("CompositorNodeRLayers")
    over = tree.nodes.new("CompositorNodeAlphaOver")
    # Standard の露出適用後に sRGB #DFDFDF となる背景色。
    grey = (((223 / 255 + 0.055) / 1.055) ** 2.4) / 2 ** scene.view_settings.exposure
    over.inputs["Background"].default_value = (grey, grey, grey, 1)
    tree.links.new(photo.outputs["Image"], over.inputs["Foreground"])
    output = tree.nodes.new("NodeGroupOutput")
    tree.links.new(over.outputs["Image"], output.inputs["Image"])


def main():
    if Path(bpy.data.filepath).resolve() != EXTERIOR:
        raise RuntimeError(f"次の外装ファイルを開いてから実行してください。{EXTERIOR}")
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(DESIGN.parent / "tools"))
    from prepare_blend import append_cockpit

    scene = bpy.context.scene
    append_cockpit(scene.objects["ROOT"], str(COCKPIT))

    # 参照画と同じ視点を保ち、横長の選択画面に翼端とタイヤを収める。
    scene.camera = scene.objects["Camera_front34_left"]
    camera = scene.camera.data
    camera.lens = 71.2
    camera.shift_x = -0.005
    camera.shift_y = 0.010
    scene.render.resolution_x = 1022
    scene.render.resolution_y = 575
    scene.render.resolution_percentage = 100

    scene.render.engine = "CYCLES"
    prefs = bpy.context.preferences.addons["cycles"].preferences
    if sys.platform == "darwin" and any(d.type == "METAL" for d in prefs.get_devices_for_type("METAL")):
        prefs.compute_device_type = "METAL"
        for device in prefs.devices:
            device.use = device.type == "METAL"
        scene.cycles.device = "GPU"
    scene.cycles.samples = 128
    scene.cycles.use_denoising = True
    scene.view_settings.view_transform = "Standard"
    scene.view_settings.look = "None"
    scene.view_settings.exposure = -1.05
    add_backdrop(scene)

    scene.render.image_settings.file_format = "JPEG"
    scene.render.image_settings.color_mode = "RGB"
    scene.render.image_settings.quality = 90
    scene.render.filepath = str(UI / "preview.jpg")
    bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    main()
