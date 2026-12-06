"""Rebuild the coachwork, original livery, cameras, comparisons and inspection report.
Run from any directory with blender -b --python /absolute/path/to/build_exterior.py.
"""
from pathlib import Path
import sys
import json
import os
import subprocess
import bpy
from mathutils import Matrix, Vector
SCRIPTS=Path(__file__).resolve().parent
OUT=SCRIPTS.parent
sys.path.insert(0,str(SCRIPTS))
sys.dont_write_bytecode=True
from coachwork import Geometry, frame, cabin, lights, powertrain
from panels import build_panels
import running_gear, camera_match
from audit import audit


def authoring_hardpoints(hp, scale):
    """Convert the installed dimensions to the units of the original mesh recipes."""
    def point(coords):
        return [value / scale for value in coords]

    return {
        "wheels": {
            wheel: {
                "wheel_centre": point(data["wheel_centre"]),
                "points": {key: point(coords) for key, coords in data["points"].items()},
            }
            for wheel, data in hp["wheels"].items()
        },
        "tyre_radius": {key: value / scale for key, value in hp["tyre_radius"].items()},
        "spring": {key: value / scale for key, value in hp["spring"].items()},
    }


def bake_vehicle_size(root, scale):
    # Every parent inverse is identity. Scaling each parent-relative offset
    # and each local mesh gives the same dilation in world space at all depths.
    dilation = Matrix.Scale(scale, 4)
    for mesh in {obj.data for obj in root.children_recursive if obj.type == 'MESH'}:
        mesh.transform(dilation)
    for obj in [root, *root.children_recursive]:
        obj.location *= scale
        if obj.type == 'EMPTY':
            obj.empty_display_size *= scale
    bpy.context.view_layer.update()


def materials(scale):
    specs={
        'paint':((.89,.83,.815),.0,.45),'plastic_white':((.79,.77,.72),.06,.35),
        'canopy_blue':((.008,.030,.17),.14,.115),'trim_black':((.015,.018,.022),.12,.44),
        'frame_black':((.028,.033,.037),.72,.31),'metal':((.39,.407,.408),.68,.39),
        'chrome':((.70,.73,.75),.94,.21),'damper_yellow':((.98,.55,.012),.41,.30),
        'glass_light':((.85,.87,.83),.20,.16),'light_emit':((.74,.62,.42),.28,.30),
        'glass_head_reflector':((.70,.73,.75),.94,.21),
        'glass_light_red':((.381326,.005182,.007499),.08,.22),
        'tyre':((.031,.030,.028),.03,.68),'rim':((.81,.78,.69),.13,.38)}
    mats={}
    for name,(color,sheen,rough) in specs.items():
        m=bpy.data.materials.new(name)
        m.use_nodes=True
        tree=m.node_tree
        bs=tree.nodes.get('Principled BSDF')
        bs.inputs['Base Color'].default_value=(*color,1)
        bs.inputs['Metallic'].default_value=sheen
        bs.inputs['Roughness'].default_value=rough
        m.diffuse_color=(*color,1)
        if name in ('canopy_blue','glass_light','glass_light_red'):
            opacity={'canopy_blue':.55,'glass_light':.22,'glass_light_red':.94}[name]
            bs.inputs['Alpha'].default_value=opacity
            bs.inputs['Coat Weight'].default_value=.56
            bs.inputs['Coat Roughness'].default_value=.10
            m.diffuse_color=(*color,opacity)
            m.surface_render_method='BLENDED'
            m.use_transparency_overlap=False
            m.use_backface_culling=False
        if name == 'glass_head_reflector':
            bs.inputs['Alpha'].default_value = .82
            m.diffuse_color = (*color, .82)
            m.surface_render_method = 'BLENDED'
            m.use_transparency_overlap = False
        if name in ('glass_light_red', 'glass_head_reflector'):
            m['kn5_alpha'] = bs.inputs['Alpha'].default_value
        if name in ('paint','rim','damper_yellow'):
            bs.inputs['Coat Weight'].default_value=.09
            bs.inputs['Specular IOR Level'].default_value=.26
            bs.inputs['Coat Roughness'].default_value=.24
        if name=='light_emit':
            info=tree.nodes.new('ShaderNodeObjectInfo')
            for dest in ['Base Color','Emission Color']:
                tree.links.new(info.outputs['Color'],bs.inputs[dest])
            bs.inputs['Emission Strength'].default_value=.11
            # Daylight finish on the dish. The original bulb and the rear emitters
            # keep the Object Info shader. AC drives emission on the entire mesh.
            dish = tree.nodes.new('ShaderNodeBsdfPrincipled')
            rgb, metallic, roughness = specs['chrome']
            dish.inputs['Base Color'].default_value = (*rgb, 1)
            dish.inputs['Metallic'].default_value = metallic
            dish.inputs['Roughness'].default_value = roughness
            mask = tree.nodes.new('ShaderNodeAttribute')
            mask.attribute_name = 'reflector_surface'
            mix = tree.nodes.new('ShaderNodeMixShader')
            tree.links.new(mask.outputs['Fac'], mix.inputs[0])
            tree.links.new(bs.outputs[0], mix.inputs[1])
            tree.links.new(dish.outputs[0], mix.inputs[2])
            tree.links.new(mix.outputs[0], tree.nodes.get('Material Output').inputs['Surface'])
        if name in ('paint','tyre','metal','frame_black','rim','plastic_white'):
            noise=tree.nodes.new('ShaderNodeTexNoise')
            tex=tree.nodes.new('ShaderNodeTexCoord')
            tree.links.new(tex.outputs['Object'],noise.inputs['Vector'])
            noise.inputs['Scale'].default_value=(650 if name in ('tyre','metal') else 1050) / scale
            noise.inputs['Detail'].default_value=2.4
            bump=tree.nodes.new('ShaderNodeBump')
            bump.inputs['Strength'].default_value=.19 if name in ('tyre','metal') else .10
            bump.inputs['Distance'].default_value=(.00065 if name=='tyre' else .00021) * scale
            tree.links.new(noise.outputs['Fac'],bump.inputs['Height'])
            tree.links.new(bump.outputs['Normal'],bs.inputs['Normal'])
        if name in ('frame_black','metal','tyre'):
            fleck=tree.nodes.new('ShaderNodeTexNoise')
            tree.links.new(tex.outputs['Object'],fleck.inputs['Vector'])
            fleck.inputs['Scale'].default_value=(78 if name=='tyre' else 112) / scale
            fleck.inputs['Detail'].default_value=3.2
            ramp=tree.nodes.new('ShaderNodeValToRGB')
            ramp.color_ramp.elements[0].position=.44
            ramp.color_ramp.elements[0].color=(*color,1)
            ramp.color_ramp.elements[1].position=.76
            dust={'frame_black':(.078,.061,.046),'metal':(.29,.26,.22),'tyre':(.066,.057,.045)}[name]
            ramp.color_ramp.elements[1].color=(*dust,1)
            tree.links.new(fleck.outputs['Fac'],ramp.inputs['Fac'])
            tree.links.new(ramp.outputs['Color'],bs.inputs['Base Color'])
        mats[name]=m
    return mats


def export_lamp_materials(mats):
    # AC reads DDS colour and alpha. Blender node colours alone do not reach KN5.
    tools = OUT.parents[1] / 'tools'
    sys.path.insert(0, str(tools))
    from mathutils import Color
    from textures import DEFAULTS, dds_bytes

    directory = OUT / 'kn5_materials'
    directory.mkdir(exist_ok=True)
    registry = json.loads((tools / 'materials.json').read_text())
    for name in ('glass_light_red', 'glass_head_reflector'):
        material = mats[name]
        linear = material.diffuse_color
        srgb = Color(linear[:3]).from_scene_linear_to_srgb()
        rgb = tuple(round(c * 255) for c in srgb)
        if name == 'glass_head_reflector':
            rgb = DEFAULTS['chrome.dds'][1][:3]
        rgba = (*rgb, round(linear[3] * 255))
        texture = name + '.dds'
        (directory / texture).write_bytes(dds_bytes(4, rgba))
        # Standard alpha blending passes the separately switched emitter behind
        # each lens. Keep the silver reflector's original KN5 specular response.
        registry[name] = dict(registry['chrome'], blend=1, tex=[['txDiffuse', 0, texture]])
        if name == 'glass_light_red':
            registry[name]['props'] = [[key, .26 if key == 'ksSpecular' else value]
                                       for key, value in registry[name]['props']]
    (directory / 'materials.json').write_text(json.dumps(registry, indent=1) + '\n')


def studio(scene, scale):
    scene.render.engine='BLENDER_EEVEE'
    scene.render.film_transparent=True
    scene.render.image_settings.color_mode='RGBA'
    scene.render.image_settings.file_format='PNG'
    scene.render.image_settings.color_depth='8'
    scene.view_settings.view_transform='Standard'
    scene.view_settings.look='None'
    scene.view_settings.exposure=-.88
    scene.world=bpy.data.worlds.new('Softbox studio')
    scene.world.use_nodes=True
    t=scene.world.node_tree
    bg=t.nodes.get('Background')
    hdr=next(Path(bpy.utils.resource_path('SYSTEM')).glob('datafiles/studiolights/world/courtyard.exr'),None)
    if hdr is None:
        hdr=next(Path(bpy.app.binary_path).resolve().parents[1].glob('Resources/*/datafiles/studiolights/world/courtyard.exr'),None)
    if hdr:
        env=t.nodes.new('ShaderNodeTexEnvironment')
        env.image=bpy.data.images.load(str(hdr))
        env.image.pack()
        t.links.new(env.outputs['Color'],bg.inputs['Color'])
    bg.inputs['Strength'].default_value=.28
    coll=bpy.data.collections.new('Photography lights')
    scene.collection.children.link(coll)
    for name,pos,energy,w,h,color in [
        ('Overhead softbox',(-2.6,2.8,4.3),220,3.5,1.9,(1,.99,.98)),
        ('Front fill',(2.7,2.3,2.35),170,2.5,1.9,(.98,.99,1)),
        ('Rear strip',(-.6,-3.2,2.8),191,2.8,.80,(1,.99,.98)),
        ('Wheel bounce',(-3,.3,1.0),93,1.6,.8,(1,1,1))]:
        light=bpy.data.lights.new(name,'AREA')
        light.use_shadow_jitter=True
        light.energy=energy*scale**2;light.shape='RECTANGLE';light.size=w*scale;light.size_y=h*scale;light.color=color
        obj=bpy.data.objects.new(name,light);coll.objects.link(obj);obj.location=pos
        obj.rotation_euler=(Vector((0,0,.49))-obj.location).to_track_quat('-Z','Y').to_euler()
        obj.location *= scale


def floor_for_photography(scale):
    # The temporary photographic sweep is created after the vehicle file is saved.
    mesh=bpy.data.meshes.new('Studio floor')
    from math import pi,cos,sin
    profile=[(2.,-.0015),(12.,-.0015)]+[(12+4*sin(i*pi/36),4*(1-cos(i*pi/36))-.0015) for i in range(1,19)]+[(16,16)]
    n=128
    vertices=[(r*cos(2*pi*j/n),r*sin(2*pi*j/n),z) for r,z in profile for j in range(n)]
    rings=[(k*n+j,k*n+(j+1)%n,(k+1)*n+(j+1)%n,(k+1)*n+j) for k in range(len(profile)-1) for j in range(n)]
    mesh.from_pydata(vertices,[],[tuple(range(n))]+[tuple(reversed(face)) for face in rings])
    mesh.transform(Matrix.Scale(scale, 4))
    for face in mesh.polygons:face.use_smooth=True
    ob=bpy.data.objects.new('Studio floor',mesh)
    bpy.context.scene.collection.objects.link(ob)
    m=bpy.data.materials.new('Studio floor');m.use_nodes=True
    bs=m.node_tree.nodes.get('Principled BSDF')
    bs.inputs['Base Color'].default_value=(.17,.192,.197,1)
    bs.inputs['Roughness'].default_value=.84
    bs.inputs['Emission Color'].default_value=(.18,.206,.217,1)
    bs.inputs['Emission Strength'].default_value=.43
    mesh.materials.append(m)
    return ob


def render(scene,cams,folder,pct):
    folder.mkdir(exist_ok=True)
    scene.render.resolution_percentage=pct
    for key,cam in cams.items():
        scene.camera=cam
        scene.render.filepath=str(folder/f'render_{key}.png')
        bpy.ops.render.render(write_still=True)


def render_tail_detail(scene, rear_camera, scale):
    # Move a copy after saving. Keep the four installed cameras identical to 04d.
    camera = rear_camera.copy()
    camera.data = rear_camera.data.copy()
    scene.collection.objects.link(camera)
    target = Vector((-.333, -1.145, .716)) * scale
    camera.location = target + Vector((-.18, -.62, .105)) * scale
    camera.rotation_euler = (target-camera.location).to_track_quat('-Z', 'Y').to_euler()
    camera.data.lens = 116
    render(scene, {'tail_lamps':camera}, OUT, 100)
    scene.camera = rear_camera
    bpy.data.objects.remove(camera, do_unlink=True)


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.preferences.filepaths.save_version=0
    hp=json.loads((OUT.parent/'hardpoints.json').read_text())
    scale=json.loads((OUT.parents[1]/'tools'/'spec.json').read_text())['scale']['v']
    scene=bpy.context.scene
    scene.unit_settings.system='METRIC'
    root=bpy.data.objects.new('ROOT',None)
    bpy.context.collection.objects.link(root)
    root.empty_display_size=.09
    mats=materials(scale)
    g=Geometry(root,mats)
    frame(g);cabin(g);lights(g);powertrain(g)
    panels=build_panels(g)
    g.finish()
    panels.finish(OUT,camera_match.external_python())
    tree=mats['paint'].node_tree
    tex=tree.nodes.new('ShaderNodeTexImage')
    tex.image=bpy.data.images.load(str(OUT/'paint_livery.png'))
    tex.image.pack(); tex.image.filepath='//paint_livery.png'
    tree.links.new(tex.outputs['Color'],tree.nodes.get('Principled BSDF').inputs['Base Color'])
    lacquer=tree.nodes.get('Principled BSDF')
    lacquer.inputs['IOR'].default_value=1.30
    lacquer.inputs['Specular IOR Level'].default_value=.10
    lacquer.inputs['Coat Weight'].default_value=.035
    # Screen-printed pigment has a matte component beneath its clear protective layer.
    pigment=tree.nodes.new('ShaderNodeBsdfDiffuse')
    pigment.inputs['Roughness'].default_value=.36
    tree.links.new(tex.outputs['Color'],pigment.inputs['Color'])
    mix=tree.nodes.new('ShaderNodeMixShader')
    mix.inputs[0].default_value=.96
    tree.links.new(lacquer.outputs[0],mix.inputs[1]);tree.links.new(pigment.outputs[0],mix.inputs[2])
    tree.links.new(mix.outputs[0],tree.nodes.get('Material Output').inputs['Surface'])
    running_gear.build(root,mats,authoring_hardpoints(hp, scale))
    for ob in root.children_recursive:
        if ob.name.startswith('LIGHT_'):
            ob.color=(.82,.70,.48,1) if 'HEAD' in ob.name else (.67,.64,.56,1) if 'REVERSE' in ob.name else (.53,.005,.008,1)
        if ob.type=='EMPTY':ob.empty_display_size=.033
    for axle,y,w,z in [('F',.875,.702,.315),('R',-.875,.7237,.355)]:
        for suffix,sign in [('L',-1),('R',1)]:g.land['hub_'+suffix+axle]=(sign*w,y,z)
    bake_vehicle_size(root, scale)
    studio(scene, scale)
    cams=camera_match.setup(scene,OUT,g.land,scale)
    for obj in scene.objects:
        if obj.type in {'CAMERA','LIGHT'}:
            obj.parent=root
            obj['photography_only']=True
    scene.camera=cams['front34_left']
    bpy.context.view_layer.update()
    # Store the camera framing in modelling viewports and keep rig handles out of the picture.
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type=='VIEW_3D':
                sp=area.spaces.active;sp.region_3d.view_perspective='CAMERA'
                sp.overlay.show_overlays=False
                sp.shading.color_type='TEXTURE'
                sp.shading.type='MATERIAL'
    if '--draft' in sys.argv:
        scene.eevee.taa_render_samples=24
        floor_for_photography(scale)
        render(scene,cams,OUT/'.review',45)
        return
    scene.eevee.taa_render_samples=64
    scene.render.filepath='//render_front34_left.png'
    export_lamp_materials(mats)
    metrics=audit(root,mats,hp,OUT,scale)
    print('AUDIT',metrics['errors'],flush=True)
    if metrics['errors']:raise RuntimeError(metrics['errors'])
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT/'dash_emperor_exterior.blend'),compress=True)
    floor_for_photography(scale);render(scene,cams,OUT,100)
    render_tail_detail(scene, cams['rear'], scale)
    camera_match.compare(OUT, scale)
    body=(SCRIPTS/'report_notes.md').read_text()
    camera=(OUT/'compare'/'camera.md').read_text()
    (OUT/'report.md').write_text(body+'\n\n'+metrics['summary']+'\n\n'+camera+'\n\n'+metrics['mesh_table']+'\n')
    if '--kn5' in sys.argv:
        subprocess.run([camera_match.external_python(), '-B', str(SCRIPTS/'export_lamp_kn5.py')], check=True)
    print('EXTERIOR_READY',flush=True)

if __name__=='__main__':main()
