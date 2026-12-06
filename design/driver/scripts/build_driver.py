"""Build the driver, save in rest pose, then photograph the two poses."""
from pathlib import Path
import sys

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
DRIVER = HERE.parent
sys.path[:0] = [str(HERE), str(DRIVER.parents[1]/'tools')]

import bpy
from mathutils import Vector
from driver_rig import skeleton, animate
from helmet import make_head
from gloves import make_gloves
from suit import make_body
from portrait import render


def build(directory=DRIVER, side_width=False):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.preferences.filepaths.save_version = 0
    arm = skeleton()
    body = make_body(side_width=side_width)
    hands = make_gloves()
    for part in (body,hands):
        part.parent = arm
        mod = part.modifiers.new('Driver skin','ARMATURE')
        mod.object = arm
        mod.use_deform_preserve_volume = False
    for part in make_head():
        world = part.matrix_world.copy()
        part.parent = arm
        part.parent_type = 'BONE'
        part.parent_bone = 'DRIVER:RIG_Head'
        bpy.context.view_layer.update()
        part.matrix_world = world
    animate(arm)
    scene = bpy.context.scene
    scene.unit_settings.system = 'METRIC'
    arm.select_set(False)
    bpy.context.view_layer.objects.active = body
    for area in bpy.context.screen.areas:
        if area.type == 'VIEW_3D':
            space = area.spaces.active
            space.region_3d.view_distance = 2.65
            space.region_3d.view_location = (0,0,.85)
            space.region_3d.view_rotation = Vector((.65,-1,-.09)).to_track_quat('-Z','Y')
            space.region_3d.view_perspective = 'ORTHO'
            space.overlay.show_overlays = False
            space.shading.color_type = 'TEXTURE'
    for part in (body,hands):
        for vertex in part.data.vertices:
            weights = [g.weight for g in vertex.groups if g.weight > 0]
            assert 1 <= len(weights) <= 4 and abs(sum(weights)-1)<.0001, (part.name,vertex.index,weights)
    for mat in bpy.data.materials:
        if mat.users and mat.use_nodes:
            shader = mat.node_tree.nodes.get('Principled BSDF')
            assert shader and shader.inputs['Base Color'].is_linked, mat.name
    (directory/'renders').mkdir(parents=True,exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(directory/'dash_emperor_driver.blend'),compress=True)
    return arm


if __name__ == '__main__':
    args = sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else []
    side_width = '--side-width' in args
    directory = DRIVER/'variants'/'side_width' if side_width else DRIVER
    build(directory,side_width=side_width)
    if '--model-only' not in args:
        render(directory)
        if not side_width and '--standing-only' not in args:
            from fit_render import run
            run()
