"""Four independent mechanical gauges. Local XY is the dial plane, +Y points down."""
import math
from pathlib import Path
import subprocess

import bmesh
import bpy
from mathutils import Vector


# Short name, x, z, housing radius, rest angle from 12 o'clock clockwise.
GAUGES = [('OIL', -.110, .002, .034, -90),
          ('RPM', 0, .013, .066, -132),
          ('TEMP', .110, .002, .034, -90),
          ('FUEL', .307, .017, .034, -67.5)]
from controls import BOARD, DASH_UP, DASH_FRONT

TILT = -math.pi / 2 - math.atan(.27)


def material(name, rgb, metallic, roughness):
    mat = bpy.data.materials.new('interior_' + name)
    mat.diffuse_color = (*rgb, 1)
    mat.use_nodes = True
    bs = mat.node_tree.nodes.get('Principled BSDF')
    bs.inputs['Base Color'].default_value = (*rgb, 1)
    bs.inputs['Metallic'].default_value = metallic
    bs.inputs['Roughness'].default_value = roughness
    return mat


def ink_material(out):
    generator = Path(__file__).with_name('print_dials.py')
    png = subprocess.check_output(['/usr/bin/python3', '-B', str(generator)])
    image_path = out / 'interior_dial_print.png'
    image_path.write_bytes(png)
    image = bpy.data.images.load(str(image_path))
    image.pack()
    image.filepath = '//interior_dial_print.png'
    mat = material('gauge_face', (.025, .025, .027), .03, .70)
    tree = mat.node_tree
    tex = tree.nodes.new('ShaderNodeTexImage')
    tex.image = image
    tree.links.new(tex.outputs['Color'], tree.nodes.get('Principled BSDF').inputs['Base Color'])
    return mat


def mesh_piece(name, vertices, faces, mat, parent, centre=None, smooth=False):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(mesh)
    bm.free()
    mesh.materials.append(mat)
    if smooth:
        for face in mesh.polygons:
            face.use_smooth = len(face.vertices) == 4
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    obj.parent = parent
    if centre is not None:
        obj.location = centre
        obj.rotation_euler.x = TILT
    return obj


def turn(name, profile, mat, parent, centre=None, *, steps=32, hollow=False, smooth=True):
    # Profile runs from back to front. For a hollow part the last ring joins the first.
    points = []
    faces = []
    for radius, depth in profile:
        for i in range(steps):
            angle = 2 * math.pi * i / steps
            points.append((radius * math.cos(angle), radius * math.sin(angle), depth))
    count = len(profile)
    for j in range(count if hollow else count - 1):
        k = (j + 1) % count
        for i in range(steps):
            n = (i + 1) % steps
            faces.append((j*steps+i, j*steps+n, k*steps+n, k*steps+i))
    if not hollow:
        faces.extend([tuple(range(steps)), tuple(range((count-1)*steps, count*steps))])
    return mesh_piece(name, points, faces, mat, parent, centre, smooth)


def pointer(name, angle, radius, parent, mat):
    # Lancet tip and short counterweight sit in front of the printed dial.
    outline = [(-.025,-.15),(-.042,-.09),(-.032,.25),(-.012,.77),(0,.855),
               (.012,.77),(.032,.25),(.042,-.09),(.025,-.15)]
    a = math.radians(angle)
    points = []
    for z in (-.00035, .00035):
        for lateral, along in outline:
            x = (math.cos(a)*lateral + math.sin(a)*along) * radius
            y = (math.sin(a)*lateral - math.cos(a)*along) * radius
            points.append((x,y,z))
    n = len(outline)
    faces = [tuple(range(n)),tuple(range(n,2*n))]
    faces.extend([(i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n)])
    return mesh_piece(name, points, faces, mat, parent)


def build(root, out):
    out = Path(out)
    face_mat = ink_material(out)
    brass = material('gauge_case', (.063,.065,.067), .77, .28)
    satin = material('gauge_crimp', (.13,.14,.147), .78, .28)
    rubber = material('gauge_packing', (.011,.014,.016), .05, .63)
    orange = material('gauge_pointer', (.92,.16,.032), .18, .34)
    black = material('gauge_collet', (.022,.025,.027), .52, .32)
    lens = material('gauge_crystal', (.25,.34,.39), .1, .13)
    lens.surface_render_method = 'BLENDED'
    lens.use_transparency_overlap = False
    lens.diffuse_color = (.25,.34,.39,.045)
    crystal = lens.node_tree.nodes.get('Principled BSDF')
    crystal.inputs['Alpha'].default_value = .045
    crystal.inputs['Coat Weight'].default_value = .45

    fixed_plane = bpy.data.objects.new('Instrument mounting plane', None)
    bpy.context.collection.objects.link(fixed_plane)
    fixed_plane.parent = root
    fixed_plane.location = BOARD + .007*DASH_FRONT
    fixed_plane.rotation_euler.x = TILT
    fixed_plane.empty_display_size = .015
    bpy.context.view_layer.update()
    to_plane = fixed_plane.matrix_world.inverted()
    for atlas_cell, (name, x, z, r, rest) in enumerate(GAUGES):
        tag = name.capitalize()
        centre = fixed_plane.location + Vector((x,0,0)) + DASH_UP*z
        turn(tag+' compression gasket', [(r*1.01,.0088),(r*1.01,.0045),(r*.87,.0037),(r*.87,.0088)],
             rubber, root, centre, steps=24, hollow=True)
        turn(tag+' rolled case', [(r*.938,.017),(r*.945,.0058),
             (r,.0038),(r,.0002),(r*.985,-.0017),(r*.935,-.003),
             (r*.900,-.0021),(r*.895,.0022),(r*.89,.017)],
             brass, root, centre, steps=48 if name=='RPM' else 32, hollow=True)
        turn(tag+' bright rim', [(r*.977,-.0019),(r*.961,-.0027),(r*.948,-.0031),
             (r*.937,-.0028)], satin, root, centre, hollow=True)

        # A thin closed printed disc, with UVs shared by all four gauges.
        face_r = r * .914
        face = turn(tag+' printed scale', [(face_r,.0028),(face_r,.0018)],
                    face_mat, root, centre, smooth=False)
        uv = face.data.uv_layers.new(name='DialAtlas')
        for loop in face.data.loops:
            p = face.data.vertices[loop.vertex_index].co
            u = (atlas_cell % 2 + .5 + .5*p.x/face_r) / 2
            v = 1 - (atlas_cell // 2 + .5 + .5*p.y/face_r) / 2
            uv.data[loop.index].uv = (u,v)

        pivot = bpy.data.objects.new('ARROW_'+name, None)
        bpy.context.collection.objects.link(pivot)
        pivot.parent = fixed_plane
        pivot.location = to_plane @ Vector(centre)
        pivot.empty_display_type = 'PLAIN_AXES'
        pivot.empty_display_size = .012
        pivot['rest_clockwise_from_noon_deg'] = rest
        pivot['minimum_clockwise_from_noon_deg'] = -132 if name=='RPM' else -90
        pivot['maximum_clockwise_from_noon_deg'] = 132 if name=='RPM' else 90
        pointer(tag+' vermilion needle', rest, face_r, pivot, orange)
        turn(tag+' needle boss', [(r*.125,.00055),(r*.143,.00012),
             (r*.143,-.00065),(r*.117,-.00115)], black, pivot, steps=24)
        turn(tag+' pivot pin', [(r*.038,-.00115),(r*.033,-.0014)],
             satin, pivot, steps=12)
        turn(tag+' shallow domed crystal', [(r*.928,-.00175),(r*.93,-.0022),
             (r*.59,-.0040),(r*.1,-.0046)],
             lens, root, centre, steps=32)
