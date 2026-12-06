"""Indexed lofts with corner UVs and weights on each cross section."""
from mathutils import Vector as V
import bpy
import bmesh


def rig(stem):
    return 'DRIVER:RIG_' + stem


def mix(a, b, t):
    return {a: 1.0 - t, b: t}


class Part:
    def __init__(self, name):
        self.name = name
        self.verts = []
        self.faces = []
        self.weights = []
        self.materials = []
        self.faceslots = []
        self.uvs = []

    def grid(self, rows, material, weights=None, uv=None, wrap=True, caps=True):
        count = len(rows[0])
        height = len(rows)
        start = len(self.verts)
        if material not in self.materials:
            self.materials.append(material)
        slot = self.materials.index(material)

        def push_face(corners):
            self.faces.append(tuple(start + i * count + (j % count) for i, j in corners))
            texcoords = []
            for i, j in corners:
                u = j / (count if wrap else count - 1)
                v = i / (height - 1)
                texcoords.append(uv(i, j, u, v) if uv else (u, v))
            self.uvs.extend(texcoords)
            self.faceslots.append(slot)

        for i, row in enumerate(rows):
            assert len(row) == count
            for j, p in enumerate(row):
                self.verts.append(tuple(p))
                w = weights(i, j, p) if callable(weights) else weights
                self.weights.append({w: 1.0} if isinstance(w, str) else w)
        for i in range(height - 1):
            for j in range(count if wrap else count - 1):
                push_face(((i, j), (i, j+1), (i+1, j+1), (i+1, j)))
        if wrap and caps:
            push_face([(0, j) for j in reversed(range(count))])
            push_face([(height - 1, j) for j in range(count)])

    def finish(self):
        mesh = bpy.data.meshes.new(self.name)
        mesh.from_pydata(self.verts, [], self.faces)
        obj = bpy.data.objects.new(self.name, mesh)
        bpy.context.collection.objects.link(obj)
        for mat in self.materials:
            mesh.materials.append(mat)
        mesh.polygons.foreach_set('material_index', self.faceslots)
        for poly in mesh.polygons:
            poly.use_smooth = True
        uv = mesh.uv_layers.new(name="UVMap")
        uv.data.foreach_set('uv', [v for p in self.uvs for v in p])
        groups = {}
        for idx, weights in enumerate(self.weights):
            if not weights:
                continue
            for name, weight in weights.items():
                if weight <= 1e-8:
                    continue
                if name not in groups:
                    groups[name] = obj.vertex_groups.new(name=name)
                groups[name].add([idx], weight, 'REPLACE')
        bm = bmesh.new()
        bm.from_mesh(mesh)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
        bm.to_mesh(mesh)
        bm.free()
        mesh.update()
        return obj
