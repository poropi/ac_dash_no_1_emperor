"""Blender -b --python design/cockpit/scripts/build_cockpit.py"""
from pathlib import Path
import math
import sys

import bpy
from mathutils import Vector as V

sys.dont_write_bytecode=True
HERE=Path(__file__).resolve().parent
OUT=HERE.parent
EXTERIOR=OUT.parent/'exterior'/'dash_emperor_exterior.blend'
sys.path.insert(0,str(HERE))

from fabrication import Parts
from finishes import finish
from controls import wheel,panel,shift,pedals,HUB,AXIS

from tub import cabin
import dials


DRIVER=OUT.parent/'driver'
sys.path.insert(0,str(DRIVER/'scripts'))
from seated_pose import pose_character, RIG, MESHES, RIG_CENTER
from controls import PEDAL_FACES


def empty(name,location,parent=None,size=.025):
    ob=bpy.data.objects.new(name,None)
    bpy.context.scene.collection.objects.link(ob)
    ob.parent=parent;ob.location=location
    ob.empty_display_size=size
    return ob


def destination():
    folder = OUT/'variants'/'close_reach' if '--close-reach' in sys.argv else OUT
    return folder/'dash_emperor_cockpit.blend'


def build(*, save=True):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene=bpy.context.scene
    scene.unit_settings.system='METRIC'
    scene.unit_settings.scale_length=1
    root=empty('COCKPIT_HR',(0,0,0))
    with bpy.data.libraries.load(str(DRIVER/'dash_emperor_driver.blend'),link=False) as (_, loaded):
        loaded.objects=[RIG,*MESHES]
    for obj in loaded.objects:
        scene.collection.objects.link(obj)
    scene.frame_set(2)
    rig, body, gloves, helmet, visor = loaded.objects
    eye=empty('DRIVER_EYE',pose_character(rig,HUB,AXIS,PEDAL_FACES),root)
    empty('DRIVER_HIP',RIG_CENTER,root)
    column_mount=empty('Column mounting plane',HUB,root)
    column_mount.rotation_euler.x=-math.atan2(AXIS.y,AXIS.z)
    steer=empty('STEER_HR',(0,0,0),column_mount)
    steer['motion_axis']='local Z'
    materials=finish()
    g=Parts(root,materials)
    from upholstery import fitted_seat
    h_point=fitted_seat(g,body,rig,helmet,visor)
    empty('SEAT_H_POINT',h_point,root)
    for obj in (body,gloves,helmet,visor,rig):
        bpy.data.objects.remove(obj,do_unlink=True)
    scene.frame_set(1)
    wheel(g);panel(g);shift(g)
    pedals(g)
    cabin(g)
    g.build({name:steer for name in g.parts if name.startswith('Handwheel |')})
    dials.build(root,OUT)
    bpy.context.view_layer.update()
    bpy.data.orphans_purge(do_recursive=True)
    # Open the standalone asset at a readable three-quarter angle.
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type=='VIEW_3D':
                sp=area.spaces.active
                sp.overlay.show_overlays=False
                sp.shading.color_type='MATERIAL'
                sp.shading.light='STUDIO';sp.shading.show_cavity=True
                sp.shading.cavity_type='WORLD';sp.clip_start=.002
                sp.region_3d.view_rotation=V((.83,.66,-1.10)).to_track_quat('-Z','Y')
                sp.region_3d.view_distance=2.0
                sp.region_3d.view_location=(0,.13,.845)
    bpy.context.preferences.filepaths.save_version=0
    if save:
        path = destination()
        path.parent.mkdir(parents=True, exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=str(path),compress=True)
    return eye


if __name__=='__main__':
    build()
    if '--model-only' not in sys.argv:
        from fit_render import run
        run(cockpit_file=destination())
