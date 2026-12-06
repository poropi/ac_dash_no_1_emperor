"""Full-face racing helmet. Coordinates and profiles are in metres, facing +Y."""
from math import cos, pi, radians, sin

import bpy
import numpy as np
from mathutils import Vector


def bitmap(name, rgb):
    """Build an eight-bit sRGB PNG in memory, including the packed file."""
    height, width = rgb.shape[:2]
    image = bpy.data.images.new(name, width, height, alpha=False)
    image.colorspace_settings.name = 'sRGB'
    rgba = np.ones((height, width, 4), dtype=np.float32)
    rgba[:, :, :3] = rgb / 255.0
    image.pixels.foreach_set(rgba.ravel())
    image.update()
    image.pack()
    return image


def finish(name, tex, roughness, metallic=0):
    mat = bpy.data.materials.new('driver_' + name)
    mat.use_nodes = True
    node = next(n for n in mat.node_tree.nodes if n.type == 'BSDF_PRINCIPLED')
    node.inputs['Roughness'].default_value = roughness
    node.inputs['Metallic'].default_value = metallic
    color = mat.node_tree.nodes.new('ShaderNodeTexImage')
    color.image = tex
    color.extension = 'EXTEND'
    mat.node_tree.links.new(color.outputs['Color'], node.inputs['Base Color'])
    mat.node_tree.nodes.active = color
    return mat


def helmet_materials():
    height = 1024
    rgb = np.broadcast_to([239., 237., 229.], (height, 8, 3)).copy()
    for low, high, swatch in ((1.606, 1.628, (252, 179, 46)),
                              (1.628, 1.649, (241, 141, 4)),
                              (1.649, 1.666, (222, 57, 60))):
        z = 1.42 + (np.arange(height) + .5) * .30 / height
        rgb[(low <= z) & (z < high)] = swatch
    shell = finish('helmet', bitmap('driver_helmet_lacquer.png', rgb), .245)
    # Texels along this strip hold the parts' base colours. The shader
    # distinguishes the satin metal pieces from the rubber weatherstrip.
    swatches = [(29, 29, 28), (54, 54, 52), (126, 123, 116), (171, 169, 163),
                (34, 34, 35), (194, 192, 184), (21, 21, 20), (224, 220, 210)]
    trim_map = bitmap('driver_helmet_hardware.png',
                      np.tile(np.repeat([swatches], 8, axis=1), (8, 1, 1)))
    rubber = finish('helmet_seal', trim_map, .48)
    metal = finish('helmet_hardware', trim_map, .27, .5)
    # Uniform smoke tint. The visible highlights are reflections of scene lights.
    shield_map = bitmap('driver_visor_smoke.png',
                        np.broadcast_to([31., 33., 33.], (8, 8, 3)))
    shield = finish('visor', shield_map, .145, .14)
    return shell, rubber, metal, shield


class Surface:
    def __init__(self, name, materials):
        self.name = name
        self.materials = materials
        self.verts = []
        self.faces = []
        self.face_uv = []
        self.material_index = []

    def vertex(self, xyz):
        self.verts.append(tuple(xyz))
        return len(self.verts) - 1

    def face(self, indices, material, swatch=0):
        self.faces.append(indices)
        self.material_index.append(self.materials.index(material))
        if material.name == 'driver_helmet':
            coords = []
            for idx in indices:
                x, y, z = self.verts[idx]
                # The wrap falls a few mm toward the sides and the nape.
                side = min(1., abs(x) / .113)
                back = min(1., max(0., -y / .125))
                coords.append((.5 + .48 * x / .12,
                               (z + .0065 * side**2 + .003 * back - 1.42) / .3))
        elif material.name == 'driver_visor':
            coords = [(.5 + 3.6 * self.verts[idx][0],
                       (self.verts[idx][2] - 1.47) * 6.) for idx in indices]
        else:
            coords = [((swatch + .5) / 8., .5)] * len(indices)
        self.face_uv.append(coords)

    def finish(self):
        mesh = bpy.data.meshes.new(self.name)
        mesh.from_pydata(self.verts, [], self.faces)
        for mat in self.materials:
            mesh.materials.append(mat)
        uv = mesh.uv_layers.new(name='UVMap')
        for poly, slot, coords in zip(mesh.polygons, self.material_index, self.face_uv):
            poly.material_index = slot
            poly.use_smooth = True
            for loop, point in zip(poly.loop_indices, coords):
                uv.data[loop].uv = point
        mesh.update()
        obj = bpy.data.objects.new(self.name, mesh)
        bpy.context.collection.objects.link(obj)
        return obj


# Horizontal sections of the helmet. Front and back overhangs differ at
# the chin; the max width sits above the cheeks. Top is a single crown vertex.
PROFILE = [
    # z, half width, fore-aft centre, fore-aft radius
    (1.430, .080, .018, .107), (1.440, .086, .020, .110),
    (1.452, .092, .020, .118), (1.472, .099, .017, .128),
    (1.493, .104, .016, .134), (1.515, .109, .012, .138),
    (1.548, .113, .009, .138), (1.575, .114, .007, .138),
    (1.599, .113, .006, .137), (1.616, .111, .004, .134),
    (1.633, .1065, .003, .129), (1.647, .101, .001, .121),
    (1.661, .093, -.001, .1115), (1.673, .082, -.003, .098),
    (1.683, .068, -.005, .081), (1.691, .053, -.006, .063),
    (1.697, .032, -.007, .038), (1.700, .000, -.007, .000),
]


def surface(theta, z, outset=0):
    for i in range(len(PROFILE) - 1):
        lower, upper = PROFILE[i:i + 2]
        if z <= upper[0]:
            break
    t = (z - lower[0]) / (upper[0] - lower[0])
    width, center, depth = (a + (b - a) * t for a, b in zip(lower[1:], upper[1:]))
    def power(x):
        return np.sign(x) * abs(x)**.94
    return Vector(((width + outset) * power(sin(theta)),
                   center + (depth + outset) * power(cos(theta)), z))


def sill(theta):
    return 1.438 + .043 * ((1. - cos(theta)) * .5)**.8


def aperture(theta):
    spread = min(1., abs(theta) / radians(100))
    top = 1.599 - .007 * spread**2
    bottom = 1.493 + .092 * spread**2.9
    return bottom, top


def coat(surface_mesh, paint, rubber):
    sides = 72
    rings = []
    for j in range(sides):
        theta = (j - sides // 2) * 2 * pi / sides
        hem = sill(theta)
        bottom, top = aperture(theta)
        levels = [(hem + .002, -.0055), (hem, -.0025), (hem + .001, .000),
                  (hem + .0045, .0007), (hem + .006, 0)]
        levels.extend((hem + .006 + (bottom - hem - .006) * t, 0)
                      for t in (.28, .64, 1.))
        levels.extend(((bottom + (top - bottom) * .5, 0), (top, 0)))
        levels.extend((height, 0) for height in
                      (1.604, 1.616, 1.633, 1.647, 1.661, 1.673, 1.683, 1.691, 1.697))
        rings.append([None if i == 8 and 16 < j < 56 else
                      surface_mesh.vertex(surface(theta, z, delta))
                      for i, (z, delta) in enumerate(levels)])
    for j in range(sides):
        k = (j + 1) % sides
        for i in range(len(rings[0]) - 1):
            if i in (7, 8) and 16 <= j < 56:  # cut the wraparound eye port
                continue
            surface_mesh.face((rings[j][i], rings[j][i + 1], rings[k][i + 1], rings[k][i]),
                              rubber if i < 2 else paint, 0)
    pole = surface_mesh.vertex((0., -.007, 1.7))
    for j in range(sides):
        surface_mesh.face((rings[j][-1], pole, rings[(j + 1) % sides][-1]), paint)
    # Rolled underside and textile liner. Leave a real opening around the neck.
    liner = []
    for j in range(sides):
        theta = (j - sides // 2) * 2 * pi / sides
        p = surface(theta, sill(theta))
        liner.append(surface_mesh.vertex((p.x * .79, p.y * .80, p.z + .004)))
    for j in range(sides):
        k = (j + 1) % sides
        surface_mesh.face((rings[j][0], rings[k][0], liner[k], liner[j]), rubber, 0)


def screen(mesh, glass, rubber):
    # The moulded shield fits inside a rolled rubber lip. The deeper inner
    # rings make its rim visible at grazing angles.
    cols = 41
    rows = 11
    grid = []
    for j in range(cols):
        theta = radians(-100 + 5 * j)
        low, high = aperture(theta)
        col = []
        for i in range(rows):
            t = i / (rows - 1)
            z = low + t * (high - low)
            bow = .0028 * sin(pi * t) * max(0., cos(theta * .85))
            col.append(mesh.vertex(surface(theta, z, .0017 + bow)))
        grid.append(col)
    for j in range(cols - 1):
        for i in range(rows - 1):
            mesh.face((grid[j][i], grid[j][i + 1], grid[j + 1][i + 1], grid[j + 1][i]), glass)
    # Clockwise around the visible shield face, beginning at the left temple.
    boundary = [(j, 0) for j in range(cols)]
    boundary += [(cols - 1, i) for i in range(1, rows)]
    boundary += [(j, rows - 1) for j in reversed(range(cols - 1))]
    boundary += [(0, i) for i in reversed(range(1, rows - 1))]
    inner = [grid[j][i] for j, i in boundary]
    for outset, size in ((.0023, .0005), (.0015, .0019), (-.001, .0025)):
        outer = []
        for j, i in boundary:
            theta = radians(-100 + 5 * j)
            theta += (int(j == cols-1) - int(j == 0)) * size / .12
            z = mesh.verts[grid[j][i]][2] + (int(i == rows-1) - int(i == 0)) * size
            outer.append(mesh.vertex(surface(theta, z, outset)))
        for n in range(len(inner)):
            k = (n + 1) % len(inner)
            mesh.face((inner[n], inner[k], outer[k], outer[n]), rubber, 0)
        inner = outer


def hardware_disk(mesh, theta, z, radii, material, swatches):
    """Lathed hardware placed tangent to the local (sloped) helmet shell."""
    p = surface(theta, z)
    x_axis = (surface(theta+.001, z) - surface(theta-.001, z)).normalized()
    up = (surface(theta, z+.0001) - surface(theta, z-.0001)).normalized()
    normal = up.cross(x_axis).normalized()
    up = x_axis.cross(normal).normalized()
    n = 24
    rings = []
    for radius, outset in radii:
        row = []
        for j in range(n):
            a = j * 2 * pi / n
            offset = radius * (x_axis * cos(a) + up * sin(a))
            row.append(mesh.vertex(p + offset + normal * outset))
        rings.append(row)
    for i in range(len(rings) - 1):
        for j in range(n):
            k = (j + 1) % n
            mesh.face((rings[i][j], rings[i + 1][j], rings[i + 1][k], rings[i][k]),
                      material, swatches[i])
    mesh.face(tuple(reversed(rings[-1])), material, swatches[-1])


def chin_vent(mesh, side, z_mid, mat):
    # Two narrow rounded slots per side of the chin. A stepped lip catches the
    # light while the small dark grille underneath remains recessed.
    rings = []
    theta0 = side * radians(24.)
    for length, radius, outset in ((.0265, .0035, .0002),
                                   (.026, .0030, .0013),
                                   (.0235, .00215, .0014),
                                   (.023, .0019, .0004)):
        points = []
        for end in (1, -1):
            for j in range(9):
                a = -pi/2 + j * pi/8 + (pi if end < 0 else 0)
                dx = end * (length / 2 - radius) + radius * cos(a)
                dz = radius * sin(a) + side * dx * .15
                points.append(mesh.vertex(surface(theta0 + dx/.11, z_mid+dz, outset)))
        rings.append(points)
    for i in range(len(rings) - 1):
        for j in range(len(points)):
            k = (j + 1) % len(points)
            mesh.face((rings[i][j], rings[i+1][j], rings[i+1][k], rings[i][k]), mat,
                      (7, 5, 0)[i])
    mesh.face(tuple(reversed(rings[-1])), mat, 6)


def make_head():
    paint, rubber, metal, glass = helmet_materials()
    shell = Surface('DRIVER:HELMET', [paint, rubber, metal])
    visor = Surface('DRIVER:VISOR', [glass, rubber, metal])
    coat(shell, paint, rubber)
    screen(visor, glass, rubber)
    for side in (-1, 1):
        hardware_disk(visor, side * radians(83.), 1.579,
                      [(.0125, .001), (.0124, .0034), (.0106, .0045),
                       (.0086, .0047), (.0074, .0058), (.0051, .0060), (.0037, .0053)],
                      metal, (0, 1, 0, 3, 5, 3, 2))
        hardware_disk(shell, side * radians(87.), 1.4845,
                      [(.0044, .00015), (.0039, .0011), (.0026, .0013), (.0016, .0007)],
                      metal, (2, 3, 2, 1))
        for height in (1.466, 1.478):
            chin_vent(shell, side, height, rubber)
    return [shell.finish(), visor.finish()]
