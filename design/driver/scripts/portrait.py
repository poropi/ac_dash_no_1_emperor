"""Orthographic reference plates and side-by-side contact sheet."""
from pathlib import Path
import sys


def compare(directory):
    from PIL import Image, ImageDraw, ImageFont
    root = Path(directory)
    panel = (432,648)
    sheet = Image.new('RGB',(panel[0]*6 + 16, panel[1]+42),'#25282a')
    draw = ImageDraw.Draw(sheet)
    fonts = sorted(Path('/System/Library/Fonts').glob('*角* W4.ttc'))
    font = ImageFont.truetype(str(fonts[0]),19) if fonts else ImageFont.load_default()
    for j,(name,jp) in enumerate([('front','正面'),('side','左側面'),('back','背面')]):
        for k,(folder,caption) in enumerate([('turnaround','三面図'),('renders','モデル')]):
            x = (j*2+k)*panel[0] + j*8
            source = Path(__file__).resolve().parent.parent if folder=='turnaround' else root
            with Image.open(source/folder/(name+'.png')) as src:
                sheet.paste(src.convert('RGB').resize(panel,Image.Resampling.LANCZOS),(x,42))
            title = jp+'　'+caption if fonts else name+' / '+folder
            draw.text((x+11,8),title,font=font,fill='white')
    sheet.save(root/'renders/compare.png')


def render(directory):
    import bpy
    from mathutils import Vector as V
    import subprocess
    scene = bpy.context.scene
    scene.render.engine = 'CYCLES'
    scene.cycles.samples = 20
    scene.cycles.use_denoising = True
    scene.render.resolution_x, scene.render.resolution_y = 1024,1536
    scene.render.resolution_percentage = 100
    scene.render.image_settings.color_mode = 'RGB'
    scene.view_settings.view_transform = 'Standard'
    scene.view_settings.look = 'None'
    scene.view_settings.exposure = -.23
    scene.render.dither_intensity = 0
    world = bpy.data.worlds.new('Studio white')
    scene.world = world
    world.use_nodes = True
    tree = world.node_tree
    background = tree.nodes.get('Background')
    background.inputs['Color'].default_value = (1,1,1,1)
    brightness = tree.nodes.new('ShaderNodeMapRange')
    brightness.inputs['To Min'].default_value = .27
    brightness.inputs['To Max'].default_value = 1.35
    tree.links.new(tree.nodes.new('ShaderNodeLightPath').outputs['Is Camera Ray'],brightness.inputs['Value'])
    tree.links.new(brightness.outputs[0],background.inputs['Strength'])

    def softbox(name, position, aim, power, width, height):
        data = bpy.data.lights.new(name,'AREA')
        data.shape, data.size, data.size_y, data.energy = 'RECTANGLE',width,height,power
        obj = bpy.data.objects.new(name,data)
        scene.collection.objects.link(obj)
        obj.location = position
        obj.rotation_euler = (V(aim)-obj.location).to_track_quat('-Z','Y').to_euler()
    softbox('Key',(-2.1,2.5,3.2),(0,0,1),85,2.4,3.2)
    softbox('Bounce',(2.0,1.0,1.8),(0,0,1),43,1.5,2.8)
    softbox('Rear silk',(.6,-2.3,2.5),(0,0,.95),76,2.4,3.0)
    cam = bpy.data.cameras.new('Turnaround')
    cam.type = 'ORTHO'
    cam.ortho_scale = 1.70*1536/1400
    obj = bpy.data.objects.new(cam.name,cam)
    scene.collection.objects.link(obj)
    scene.camera = obj
    for name,offset in [('front',(0,4,0)),('side',(-4,0,0)),('back',(0,-4,0))]:
        center = V((0,.026 if name=='side' else 0,.85))
        obj.location = center+V(offset)
        obj.rotation_euler = (-V(offset)).to_track_quat('-Z','Y').to_euler()
        scene.render.filepath = str(directory/'renders'/(name+'.png'))
        bpy.ops.render.render(write_still=True)
    subprocess.run(['/usr/bin/python3','-B',__file__,str(directory)],check=True)


if __name__ == '__main__':
    compare(sys.argv[-1])
