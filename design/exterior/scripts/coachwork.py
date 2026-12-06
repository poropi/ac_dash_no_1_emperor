"""Metric, hand-built coachwork. All coordinates are in the vehicle frame."""
from math import sin, cos, pi, sqrt
from collections import defaultdict
import bpy
import bmesh
from mathutils import Vector
V = Vector
TAU = 2*pi


class Geometry:
    """Collect disconnected fabricated pieces into a serviceable assembly."""
    def __init__(self, root, mats):
        self.root, self.mats = root, mats
        self.parts = defaultdict(lambda: [[], [], []])
        self.land = {}
        self.bulb_face_count = {}

    def surface(self, name, material, vertices, faces, smooth=False):
        v, f, s = self.parts[name, material]
        start = len(v)
        v.extend(tuple(p) for p in vertices)
        f.extend([start+i for i in face] for face in faces)
        s.extend([smooth]*len(faces))

    def path(self, name, mat, pts, radius, sides=12, soften=0):
        pts = [V(p) for p in pts]
        if soften and len(pts)>2:
            pts = rounded(pts, soften)
        sweep(self, name, mat, pts, [radius]*len(pts), sides)

    def turned(self, name, mat, start, axis, profile, sides=32):
        start, axis = V(start), V(axis).normalized()
        sweep(self, name, mat, [start+axis*d for d,r in profile], [r for d,r in profile], sides, axis)

    def bolt(self, name, place, axis, r=.0065, mat='metal'):
        self.turned(name,mat,place,axis,[(0,r*1.28),(.0016,r*1.28)],12)
        p=V(place)+V(axis).normalized()*.001
        self.turned(name,mat,p,axis,[(0,r),(.003,r),(.004,r*.82)],6)

    def box(self, name, mat, center, dims, bevel=.01):
        # Clipped rectangle sections give a cast or folded corner on every edge.
        x,y,z=center
        dx,dy,dz=[n/2 for n in dims]
        b=min(bevel,dx*.5,dy*.5,dz*.5)
        rings=[]
        for zz,shrink in [(-dz,b),(-dz+b,0),(dz-b,0),(dz,b)]:
            a,c=dx-shrink,dy-shrink
            t=max(.0002,min(b,a*.4,c*.4))
            rings.append([(x+i,y+j,z+zz) for i,j in
                          [(-a+t,-c),(a-t,-c),(a,-c+t),(a,c-t),
                           (a-t,c),(-a+t,c),(-a,c-t),(-a,-c+t)]])
        self.loft(name,mat,rings)

    def loft(self,name,mat,rings,smooth=False):
        n=len(rings[0])
        faces=[tuple(reversed(range(n)))]
        for i in range(len(rings)-1):
            faces.extend([(i*n+j,i*n+(j+1)%n,(i+1)*n+(j+1)%n,(i+1)*n+j) for j in range(n)])
        faces.append(tuple(range((len(rings)-1)*n,len(rings)*n)))
        self.surface(name,mat,[p for row in rings for p in row],faces,smooth)

    def finish(self):
        for (name,mat),(verts,faces,sm) in self.parts.items():
            mesh=bpy.data.meshes.new(name)
            mesh.from_pydata(verts,[],faces)
            mesh.materials.append(self.mats[mat])
            for p,s in zip(mesh.polygons,sm):
                p.use_smooth=s
            if name in self.bulb_face_count:
                silver = mesh.attributes.new('reflector_surface', 'FLOAT', 'FACE')
                for face in list(mesh.polygons)[self.bulb_face_count[name]:]:
                    silver.data[face.index].value = 1
            bm=bmesh.new()
            bm.from_mesh(mesh)
            bmesh.ops.remove_doubles(bm,verts=list(bm.verts),dist=.0000005)
            bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
            bm.to_mesh(mesh)
            bm.free()
            uv=mesh.uv_layers.new(name='UVMap')
            # Box projection at constant texel density, independently on each material.
            for p in mesh.polygons:
                axis=max(range(3),key=lambda a:abs(p.normal[a]))
                a,b=[k for k in range(3) if k!=axis]
                for li in p.loop_indices:
                    co=mesh.vertices[mesh.loops[li].vertex_index].co
                    uv.data[li].uv=(.5+co[a]*.28,.5+co[b]*.28)
            obj=bpy.data.objects.new(name,mesh)
            bpy.context.collection.objects.link(obj)
            obj.parent=self.root
            if name=='Lower sill tubes':
                obj['audit_sill']=True


def rounded(points, radius):
    out=[points[0]]
    for a,b,c in zip(points,points[1:],points[2:]):
        d=min(radius,(a-b).length*.45,(b-c).length*.45)
        l=b+(a-b).normalized()*d
        r=b+(c-b).normalized()*d
        for j in range(6):
            t=j/5
            out.append(l*(1-t)**2+b*2*t*(1-t)+r*t*t)
    out.append(points[-1])
    return out


def sweep(g,name,mat,points,radii,n,axis=None):
    flat=[]; faces=[]; norms=None
    for i,p in enumerate(points):
        d=axis if axis is not None else (points[min(i+1,len(points)-1)]-points[max(0,i-1)]).normalized()
        if norms is None:
            ref=V((0,0,1)) if abs(d.z)<.85 else V((0,1,0))
            norms=d.cross(ref).normalized()
        e=(norms-d*norms.dot(d)).normalized()
        f=d.cross(e).normalized()
        norms=e
        flat.extend(p+radii[i]*(e*cos(TAU*j/n)+f*sin(TAU*j/n)) for j in range(n))
        if i:
            faces.extend([((i-1)*n+j,(i-1)*n+(j+1)%n,i*n+(j+1)%n,i*n+j) for j in range(n)])
    g.surface(name,mat,flat,faces,True)
    # Separate polygons for the hard shading boundary at the machined ends.
    g.surface(name,mat,flat[:n]+flat[-n:],[tuple(reversed(range(n))),tuple(range(n,2*n))])


def frame(g):
    for s in [-1,1]:
        def rail(name,pts,r=.018,bend=.04):
            g.path(name,'frame_black',[(s*x,y,z) for x,y,z in pts],r,14,bend)
        rail('Lower sill tubes',[(.38,-.515,.239),(.38,.542,.239)],.019,0)
        rail('Chassis longerons',[(.30,-1.17,.286),(.38,-.51,.24),(.38,.54,.24),(.22,.77,.255),(.22,1.26,.255),(.21,1.43,.32),(.21,1.494,.269)])
        rail('Outer sill triangulation',[(.38,-.51,.245),(.392,-.29,.377),(.38,-.04,.245),(.392,.24,.374),(.38,.54,.245)],.013)
        rail('Outer sill triangulation',[(.39,-.54,.372),(.39,.55,.372)],.015)
        rail('Main roll cage',[(.358,.63,.51),(.335,.59,.746),(.254,-.033,1.046),(.249,-.17,1.057),(.34,-.57,.81),(.355,-.86,.398)],.023,.075)
        rail('Main roll cage',[(.375,-.22,.36),(.335,-.14,.765),(.26,-.155,1.075)],.022)
        rail('Rear bay tubes',[(.171,-1.14,.291),(.265,-1.06,.62),(.262,-.72,.87),(.26,-.155,1.075)],.022,.055)
        rail('Rear bay tubes',[(.171,-1.14,.291),(.195,-.80,.74),(.31,-.48,.82)],.018)
        rail('Rear bay tubes',[(.35,-1.055,.62),(.32,-.60,.64),(.38,-.46,.38)],.016)
        rail('Wing stanchion tubes',[(.24,-1.02,.62),(.225,-.84,1.073)],.021)
        rail('Wing stanchion tubes',[(.24,-.55,.65),(.225,-.84,1.073)],.016)
    for y,z,w in [(.60,.745,.356),(-.15,1.079,.26),(-.52,.79,.32),(-1.06,.62,.35),(-1.14,.29,.31),(.52,.25,.38),(-.51,.245,.38)]:
        g.path('Chassis cross tubes','frame_black',[(-w,y,z),(w,y,z)],.017,14)
    for s in [-1,1]:
        g.path('Rear bulkhead diagonals','frame_black',[(s*.32,-.555,.40),(-s*.24,-.536,.831)],.014)
    g.box('INTERIOR_PLACEHOLDER','trim_black',(0,.05,.349),(.737,1.06,.012),.003)
    # Pressed belly pans and the 4WD propeller shaft run beneath the reserved cabin.
    g.box('Tub underside', 'metal', (0,.056,.283),(.665,1.154,.012),.004)
    g.box('Engine cradle pan','metal',(0,-.815,.275),(.52,.56,.014),.006)
    g.loft('Front tub undertray','metal',[
        [(-w,y,z),(w,y,z),(w,y,z+.009),(-w,y,z+.009)]
        for y,w,z in [(.59,.331,.277),(.73,.199,.275),(1.19,.176,.279),(1.418,.116,.303)]])
    g.box('Front drive casing','metal',(0,.874,.323),(.265,.207,.168),.035)
    for s in [-1,1]:
        g.turned('Front diff output flanges','metal',(0,.875,.315),(s,0,0),[(.095,.064),(.124,.069),(.143,.049),(.151,.033)],24)
    g.path('Enclosed prop shaft','frame_black',[(0,-.75,.301),(0,.80,.307)],.019,16)
    for y in [-.716,-.11,.747]:
        g.turned('Drive shaft collars','metal',(0,y,.305),(0,1,0),[(0,.026),(.016,.028),(.028,.024)],16)
    # Bent hoops join at the lower midspan; in side view the upper rail leads the lower.
    for front,tip,wid,zh,zl,depth in [(True,1.532,.663,.393,.269,.070),(False,-1.231,.437,.691,.506,.045)]:
        sign=1 if front else -1
        name='Front nerf bars' if front else 'Rear nerf bars'
        bottom=tip-sign*depth
        lower=wid*(.917 if front else .98)
        shape=[(0,bottom,zl),(-lower,bottom,zl),(-wid,tip-sign*.018,zh-.038),
               (-wid+.018,tip,zh),(-wid+.081,tip,zh),(wid-.081,tip,zh),
               (wid-.018,tip,zh),(wid,tip-sign*.018,zh-.038),(lower,bottom,zl),(0,bottom,zl)]
        g.path(name,'frame_black',shape,.0185,20,.065)
        for s in [-1,1]:
            w=wid*.32
            g.path(name,'frame_black',[(s*w,tip,zh),(s*w,bottom,zl)],.014,14)
            if front:
                g.path(name,'frame_black',[(s*.22,1.26,.255),(s*.50,1.33,.277),(s*lower,bottom,zl)],.015,14,.045)
                g.path(name,'frame_black',[(s*.21,1.425,.319),(s*w,tip,zh)],.014,14)
            else:
                g.path(name,'frame_black',[(s*.17,-1.14,.291),(s*.198,-1.19,.362),(s*.199,bottom,zl)],.016,14,.030)
                g.path(name,'frame_black',[(s*.263,-1.06,.620),(s*.389,-1.125,.641),(s*wid*.90,tip,zh)],.014,14,.030)
            g.path('Sump guard stay','frame_black',[(s*.138,tip-sign*.039,.269 if front else .331),
                 (s*.138,tip-sign*.125,.266 if front else .282),(s*.165,tip-sign*.193,.266 if front else .285)],.010,12,.030)
        skid(g,'Front sump guard' if front else 'Rear sump guard',tip-sign*.027,sign,.184 if front else .216,.285 if front else .344,.182 if front else .204,3 if front else 4)


def skid(g,name,y,sign,z0,z1,width,count):
    # Four radial fans per aperture terminate exactly on the rectangular cell boundary.
    for k in range(count):
        xl=-width+2*width*k/count; xr=xl+2*width/count
        cx=(xl+xr)/2; cz=(z0+z1)/2
        rings=[]
        for depth,outer in [(0,True),(0,False),(.006,False),(.006,True)]:
            row=[]
            for j in range(24):
                a=TAU*j/24+pi/4
                dx, dz=cos(a),sin(a)
                if outer:
                    scale=max(abs(dx),abs(dz))
                    x,z=cx+dx/scale*(xr-xl)/2,cz+dz/scale*(z1-z0)/2
                else:
                    x,z=cx+dx*.0195,cz+dz*.0145
                row.append((x,y-sign*(depth+(z1-z)*.62),z))
            rings.append(row)
        n=len(rings[0])
        for a,b in zip(rings,rings[1:]+rings[:1]):
            g.surface(name,'metal',a+b,[(j,(j+1)%n,n+(j+1)%n,n+j) for j in range(n)])
    for x in [-width+.012,width-.012]:
        g.bolt('Guard fasteners',(x,y-sign*.007,z1-.013),(0,sign,.2))


def cabin(g):
    # Crown, wrap and rake of the windscreen are shared with its perimeter seal.
    def screen(u,v):
        x=u*(.358-.084*v)
        y=(.625-.062*u*u)*(1-v)+(-.008-.045*u*u)*v+.037*sin(pi*v)
        z=(.773-.014*u*u)*(1-v)+(1.071-.018*u*u)*v+.008*sin(pi*v)
        return V((x,y,z))
    def glass_patch(name,fn,nx,ny,flip=False):
        verts=[fn(-1+2*i/nx,j/ny) for j in range(ny+1) for i in range(nx+1)]
        quads=[(j*(nx+1)+i,j*(nx+1)+i+1,(j+1)*(nx+1)+i+1,(j+1)*(nx+1)+i) for j in range(ny) for i in range(nx)]
        # Exterior and interior share a thin edge, as in formed polycarbonate.
        normal=(verts[1]-verts[0]).cross(verts[nx+1]-verts[0]).normalized()
        if flip: normal.negate()
        inner=[p-.003*normal for p in verts]
        ct=len(verts)
        faces=quads+[tuple(ct+i for i in reversed(f)) for f in quads]
        loop=list(range(nx+1))+[j*(nx+1)+nx for j in range(1,ny+1)]+[ny*(nx+1)+i for i in range(nx-1,-1,-1)]+[j*(nx+1) for j in range(ny-1,0,-1)]
        faces += [(a,b,b+ct,a+ct) for a,b in zip(loop,loop[1:]+loop[:1])]
        g.surface(name,'canopy_blue',verts+inner,faces,True)
    glass_patch('Formed windscreen',screen,22,12)
    # Curved crown returns behind the intake plinth; the rear three-quarter window is open.
    def crown(u,t):
        a=screen(u,1)
        return a.lerp(V((u*.278,-.128,1.083-.025*u*u)),t)+V((0,0,.006*sin(pi*t)))
    glass_patch('Canopy crown',crown,22,6,True)
    g.path('Rear roof seal','trim_black',[crown(-1+i/12,1) for i in range(25)],.010,12)
    def seal(name,pts,rad=.012):
        g.path(name,'trim_black',pts,rad,12)
    for border,lo,hi in [('lower',0,.048),('upper',.956,1)]:
        pairs=[]
        for j in range(33):
            u=-1+j/16
            pairs.append([screen(u,v)+V((0,.003,.003)) for v in [lo,hi]])
        g.surface('Windscreen clamping bands','trim_black',[v for row in pairs for v in row],[(2*j,2*j+1,2*j+3,2*j+2) for j in range(32)])
    for v in [0,1]:
        seal('Windscreen retaining bead',[screen(-1+i/12,v) for i in range(25)],.014)
        for i in range(9):
            p=screen(-.94+i*.235,v)
            g.bolt('Canopy retaining screws',p+V((0,.009,.009)),(0,.52,.85),.0038)
    for s in [-1,1]:
        seal('Windscreen retaining bead',[screen(s,i/16) for i in range(17)],.010)
        pairs=[[screen(u,j/20)+V((0,.003,.002)) for u in [s,s*.945]] for j in range(21)]
        g.surface('Windscreen clamping bands','trim_black',[v for row in pairs for v in row],[(2*j,2*j+1,2*j+3,2*j+2) for j in range(20)])
        for j in range(6):
            pt=screen(s*.97,.075+.17*j)
            g.bolt('Canopy retaining screws',pt+V((0,.005,.004)),(0,.48,.88),.0038)
        def side(u,v):
            t=(u+1)/2
            pa=screen(s,v)
            pb=V((s*(.377-.099*v),-.115-.013*v,.749+.309*v))
            return pa.lerp(pb,t)+V((s*.006*sin(pi*t)*sin(pi*v),0,0))
        glass_patch('Quarter glazing '+str(s),side,14,12)
        for v in [0,1]:
            seal('Quarter window seals',[side(-1+i/8,v) for i in range(17)],.0125)
        seal('Quarter window seals',[side(1,i/16) for i in range(17)],.014)
        for i in range(6):
            p=side(-.88+i*.35,0)
            g.bolt('Canopy retaining screws',p+V((s*.013,0,0)),(s,0,.14),.004)
        for v in [.15,.42,.69,.91]:
            p=side(1,v)
            g.bolt('Canopy retaining screws',p+V((s*.012,0,0)),(s,0,.14),.004)
        g.surface('Cockpit sail infills','trim_black',[(s*.377,-.122,.744),(s*.333,-.459,.792),(s*.313,-.38,.873),(s*.354,-.10,.879)],[(0,1,2,3)])
        for p in [(s*.377,-.14,.759),(s*.338,-.427,.796),(s*.323,-.373,.851)]:
            g.bolt('Canopy retaining screws',p,(s,0,.1),.0045)
    g.land.update(glass_base=screen(0,0),side_glass_front_L=screen(-1,0),side_glass_back_L=(-.377,-.115,.749))
    # A moulded raised scoop: folded lip around an actual intake throat.
    def section(y,w,low,high):
        cut=min(.017,(high-low)*.3)
        return [(-w+cut,y,low), (w-cut,y,low), (w,y,low+cut),(w*.86,y,high-cut*.5),(w*.86-cut,y,high),(-w*.86+cut,y,high),(-w*.86,y,high-cut*.5),(-w,y,low+cut)]
    mouth=section(.078,.104,1.063,1.154)
    outer=[mouth,section(.049,.110,1.057,1.162),section(-.04,.113,1.063,1.169),
           section(-.135,.104,1.078,1.165),section(-.187,.097,1.081,1.148),section(-.24,.080,1.083,1.095)]
    inner=section(.079,.083,1.076,1.140)
    for a,b in zip(outer,outer[1:]):
        collar(g,'Intake moulding','plastic_white',a,b)
    collar(g,'Intake moulding','plastic_white',mouth,inner)
    back=section(.035,.079,1.079,1.137)
    collar(g,'Intake throat','trim_black',inner,back)
    g.surface('Intake shadow','trim_black',back,[tuple(range(8))])
    # Interwoven diamond screen cut inside the aperture.
    for sl in [-1,1]:
        for i in range(-24,25):
            a=i*.010
            p=[]
            for j in range(13):
                z=1.080+j*.0045
                x=a+sl*(z-1.112)*.85
                if abs(x)<.073: p.append((x,.060,z))
            if len(p)>1:g.path('Intake expanded mesh','metal',p,.0009,5)
    g.loft('Scoop plinth','plastic_white',[section(.202,.096,.988,1.014),section(.178,.103,.998,1.022),section(.080,.106,1.037,1.065),section(.014,.107,1.062,1.078),section(-.14,.10,1.070,1.085)])
    trim_plinth(g, screen)
    for x in [-.087,.087]:
        g.bolt('Scoop screws',(x,.178,1.021),(0,.48,.88),.0035)
    g.land.update(scoop_top=(0,.078,1.154),scoop_base=(0,.202,1.010))


def trim_plinth(g, screen):
    """Remove only the buried underside, following the cabin-facing glass skin."""
    vertices, faces, _ = g.parts['Scoop plinth', 'plastic_white']

    def solid(name, points, polygons):
        mesh = bpy.data.meshes.new(name)
        mesh.from_pydata(points, [], polygons)
        bm = bmesh.new()
        bm.from_mesh(mesh)
        bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
        bm.to_mesh(mesh)
        bm.free()
        obj = bpy.data.objects.new(name, mesh)
        bpy.context.collection.objects.link(obj)
        return obj

    # Use the windscreen's own mesh stations. The original screen() surface
    # faces the driver. A 2 mm vertical offset in authoring units stays inside
    # the glazing and gives over 2 mm normal clearance at installed scale.
    rows = [[screen(i / 11, j / 12) + V((0, 0, .002))
             for i in range(-5, 6)] for j in range(6, 13)]
    # Carry the cut just past the glass edge under the upper retaining bead.
    rows.append([p + V((0, -.008, 0)) for p in rows[-1]])
    width = len(rows[0])
    top = [p for row in rows for p in row]
    count = len(top)
    skin = [(a, a+1, a+width+1, a+width)
            for j in range(len(rows)-1) for a in range(j*width, (j+1)*width-1)]
    perimeter = (list(range(width)) + list(range(2*width-1, count, width))
                 + list(range(count-2, count-width-1, -1))
                 + list(range(count-2*width, 0, -width)))
    walls = [(a, b, b+count, a+count) for a, b in
             zip(perimeter, perimeter[1:]+perimeter[:1])]
    cutter = solid('Plinth glass clearance', top + [p - V((0, 0, .2)) for p in top],
                   skin + [tuple(i + count for i in f) for f in skin] + walls)
    blank = solid('Plinth before trimming', vertices, faces)
    modifier = blank.modifiers.new('Trim underside', 'BOOLEAN')
    modifier.operation = 'DIFFERENCE'
    modifier.solver = 'EXACT'
    modifier.object = cutter
    evaluated = blank.evaluated_get(bpy.context.evaluated_depsgraph_get())
    mesh = evaluated.to_mesh()
    g.parts['Scoop plinth', 'plastic_white'] = [
        [tuple(v.co) for v in mesh.vertices], [tuple(p.vertices) for p in mesh.polygons],
        [False] * len(mesh.polygons)]
    evaluated.to_mesh_clear()
    for obj in (blank, cutter):
        data = obj.data
        bpy.data.objects.remove(obj, do_unlink=True)
        bpy.data.meshes.remove(data)


def collar(g,name,mat,a,b):
    n=len(a)
    g.surface(name,mat,a+b,[(j,(j+1)%n,n+(j+1)%n,n+j) for j in range(n)])

def rear_lens(g, name, material, x, y, z, width):
    # One continuous moulded surface. The transverse prisms share edges
    # with the face so transparent layers never overlap at the flute crests.
    columns = max(2, round(width / .007))
    nx, nz = columns * 4, 20
    front = []
    for j in range(nz + 1):
        v = j / nz
        height = (v - .5) * .038
        half = width / 2 - max(0, abs(height) - .017)
        for i in range(nx + 1):
            u = i / nx
            edge = min(1, min(u, 1-u) * width / .0014, min(v, 1-v) * .038 / .0014)
            flute = sin(pi * v * 5) ** 2
            pillow = sin(pi * u * columns) ** 2
            depth = .0004 + edge * (.0009 + .00055*flute + .00085*flute*pillow)
            front.append((x+(2*u-1)*half, y-depth, z+height))
    stride = nx + 1
    faces = [(a, a+1, a+1+stride, a+stride)
             for j in range(nz) for a in range(j*stride, j*stride+nx)]
    rim = (list(range(nx)) + [j*stride+nx for j in range(nz)] +
           list(range(nz*stride+nx, nz*stride, -1)) + [j*stride for j in range(nz, 0, -1)])
    # Return the lip to the housing. An open back avoids a second tinted surface.
    back = [(front[k][0], y, front[k][2]) for k in rim]
    start = len(front)
    for j, k in enumerate(rim):
        nxt = (j + 1) % len(rim)
        faces.append((rim[nxt], k, start+j, start+nxt))
    g.surface(name, material, front+back, faces)


def lights(g):
    for s,side in [(-1,'L'),(1,'R')]:
        centre=V((s*.365,.820,.737))
        axle=V((0,1,.065)).normalized()
        g.land['head_'+side]=centre+axle*.072
        g.path('Lamp stays','frame_black',[(s*.32,.887,.46),(s*.35,.815,.59),(s*.365,.817,.641)],.013,14,.035)
        g.path('Lamp stays','frame_black',[(s*.295,1.07,.50),(s*.354,.815,.62)],.009,12)
        g.turned('Lamp pivot collars','metal',centre-V((0,.003,.107)),(0,0,1),[(0,.022),(.013,.022),(.019,.017)],18)
        lateral=V((1,0,0)); vertical=lateral.cross(axle).normalized()
        def optical_ring(d,r,n=64):
            return [centre+d*axle+r*(lateral*cos(TAU*j/n)+vertical*sin(TAU*j/n)) for j in range(n)]
        cup=[optical_ring(d,r) for d,r in [(-.082,.017),(-.078,.043),(-.061,.059),(-.036,.074),(0,.089),(.041,.095),(.052,.096),(.052,.093),(.036,.089)]]
        for a,b in zip(cup,cup[1:]):collar(g,'Spun lamp buckets','frame_black',a,b)
        g.surface('Spun lamp buckets','frame_black',cup[0],[tuple(range(64))])
        rings=[]
        lateral=V((1,0,0)); vertical=lateral.cross(axle).normalized()
        for d,r in [(.040,.096),(.043,.099),(.052,.100),(.059,.097),(.062,.090),(.059,.087),(.043,.087)]:
            rings.append([centre+d*axle+r*(lateral*cos(TAU*j/64)+vertical*sin(TAU*j/64)) for j in range(64)])
        for a,b in zip(rings,rings[1:]+rings[:1]):collar(g,'Headlamp bezels','chrome',a,b)
        # Reflector, a ridged backing and a convex fluted lens.
        reflector=[]
        for i in range(9):
            r=.009+.079*i/8
            reflector.append(optical_ring(.009+.047*(r/.088)**2,r,48))
        head = 'LIGHT_HEAD_' + side
        g.turned(head,'light_emit',centre,axle,[(.020,.016),(.036,.014),(.043,.007)],24)
        g.bulb_face_count[head] = len(g.parts[head, 'light_emit'][1])
        # A partially silvered reflector keeps the original daylight surface.
        # Its emissive backing follows the entire dish without sharing a plane.
        for a,b in zip(reflector,reflector[1:]):
            collar(g,'Fluted headlamp reflectors','glass_head_reflector',a,b)
        # LIGHT_* is kept at full resolution even in LOD D. Four radial bands
        # retain the outside diameter. The setback clears the finer silver dish.
        backing = [[p-axle*.0011 for p in ring] for ring in reflector[::2]]
        for a,b in zip(backing,backing[1:]):
            collar(g,head,'light_emit',a,b)
        g.turned('Headlamp optical glass '+side,'glass_light',centre,axle,[(.059,.088),(.063,.083),(.067,.068),(.070,.044),(.072,.001)],64)
        g.turned('Lamp filament caps','metal',centre,axle,[(.042,.008),(.046,.007)],20)
        for j in range(-14,15):
            x=j*.0058
            h=sqrt(.084**2-x*x)
            # Ground prism edges, just behind the outer lens.
            for sg in [-1,1]:
                a=V((x,.058,.005*sg))
                b=V((x,.059,h*sg))
                g.path('Silver lens scoring','chrome',[centre+a,centre+b],.00054,5)
        for rr in [.067,.080]:
            points=[centre+axle*.062+rr*(lateral*cos(TAU*j/64)+vertical*sin(TAU*j/64)) for j in range(65)]
            g.path('Lens concentric prisms','glass_light',points,.00115,6)
        for i in range(-15,16):
            x=i*.00545; h=sqrt(.084**2-x*x)
            pts=[]
            for j in range(11):
                z=-h+2*h*j/10
                depth=.0615+.0106*(1-(x*x+z*z)/.088**2)
                pts.append(centre+V((x,depth-.065*z,z+.065*depth)))
            g.path('Headlight lens prisms','glass_light',pts,.00105,5)
        # One rectangular taillamp per side, with distinct emitting circuits.
        x=s*.333; y=-1.115; z=.716
        g.box('Tail lamp castings','trim_black',(x,y,z),(.115,.052,.055),.007)
        g.path('Tail lamp mounts','frame_black',[(x,y+.008,z-.020),(x,y+.027,z-.046),(s*.355,-1.052,.62)],.010,10,.016)
        g.box('Tail lamp backing plates','metal',(x,y+.017,z),(.098,.008,.049),.003)
        for role,off,wid in [('TAIL',-.021,.040),('BRAKE',.017,.033),('REVERSE',.044,.014)]:
            xx=x+s*off
            g.box('LIGHT_'+role+'_'+side,'light_emit',(xx,y-.028,z),(wid,.004,.038),.002)
            lens_name = f'Tail light flutes {role}_{side}'
            material = 'glass_light' if role == 'REVERSE' else 'glass_light_red'
            rear_lens(g, lens_name, material, xx, y-.0303, z, wid)
        for xx in [x-.051,x+.051]:g.bolt('Lamp screws',(xx,y-.026,z),(0,-1,0),.003)
        g.land['tail_'+side]=(x,y-.03,z)
        # Independent colour per lamp via node Object Info.
    

def powertrain(g):
    g.box('Transaxle casing','metal',(0,-.87,.421),(.251,.333,.239),.048)
    # Bell-shaped rear inspection cover with a gasket, ribs and an offset drain boss.
    outline=[(-.101,.360),(-.082,.325),(.057,.322),(.097,.346),(.117,.432),(.094,.493),(.047,.517),(-.064,.508),(-.105,.479)]
    rings=[]
    for y,scale in [(-1.032,.95),(-1.042,1.),(-1.049,1.),(-1.050,.92),(-1.065,.88),(-1.071,.70)]:
        rings.append([(x*scale,y,.417+(z-.417)*scale) for x,z in outline])
    g.loft('Transaxle inspection cover','metal',rings)
    for j,(x,z) in enumerate(outline):
        if j%2==0:g.bolt('Gear case cap screws',(x*.85,-1.067,.417+(z-.417)*.85),(0,-1,0),.0075)
    for x in [-.057,-.019,.019,.057]:
        g.path('Sump stiffening ribs','metal',[(x,-1.062,.349),(x,-1.072,.379),(x,-1.074,.453),(x,-1.065,.482)],.004,8,.009)
    g.turned('Drain boss','metal',(.062,-1.057,.353),(0,-1,-.25),[(0,.014),(.014,.013),(.018,.009)],12)
    for y in [-.997,-.847,-.749]:
        g.box('Gearbox ribs','metal',(0,y,.423),(.258,.014,.214),.006)
    for s in [-1,1]:
        g.turned('Differential side covers','metal',(0,-.875,.355),(s,0,0),[(.10,.098),(.118,.10),(.135,.087),(.147,.052)],36)
        for j in range(6):
            a=TAU*j/6
            g.bolt('Differential screws',(s*.128,-.875+.081*cos(a),.355+.081*sin(a)),(s,0,0),.0065)
    g.box('Crankcase','metal',(0,-.795,.59),(.318,.292,.194),.033)
    g.box('Cylinder casting','metal',(0,-.775,.71),(.34,.239,.135),.025)
    for z in [.663,.688,.717,.748]:
        g.box('Cylinder cooling ribs','metal',(0,-.775,z),(.352,.247,.008),.003)
    g.box('Cylinder head','metal',(0,-.786,.791),(.361,.255,.064),.025)
    g.box('Camshaft cover','frame_black',(0,-.778,.842),(.344,.208,.062),.027)
    for j in range(6):
        g.box('Cam cover ribs','metal',(-.118+.047*j,-.779,.873),(.008,.125,.006),.002)
    for x in [-.147,-.048,.048,.147]:
        for y in [-.884,-.689]:
            g.bolt('Head studs',(x,y,.82),(0,0,1),.009)
    for x in [-.106,0,.106]:
        # Three long primary runners lead into a single left-hand collector.
        pts=[(x,-.903,.759),(x,-.958,.75),(x-.016,-.963,.676),(x-.079,-.945,.65),(-.206,-.858+x*.22,.687),(-.265,-.75,.729)]
        g.path('Three into one headers','metal',pts,.019,16,.042)
        g.turned('Exhaust flanges','metal',(x,-.901,.759),(0,-1,0),[(0,.035),(.010,.035)],20)
        g.path('Coil leads','trim_black',[(x,-.75,.873),(x+.009,-.748,.902),(x+.032,-.737,.908),(.173,-.684,.799)],.0044,9,.024)
        g.turned('Plug boots','trim_black',(x,-.749,.86),(0,0,1),[(0,.012),(.028,.012),(.036,.009)],12)
        g.path('Intake runners','metal',[(x,-.659,.76),(x,-.614,.786),(x,-.596,.852),(x,-.62,.884)],.020,16,.041)
    g.box('Inlet plenum','frame_black',(0,-.635,.891),(.288,.108,.082),.031)
    intake=[(0,-.164,1.095),(0,-.28,1.034),(0,-.403,1.024),(0,-.53,.956),(0,-.636,.918)]
    g.path('Remote air intake','trim_black',intake,.045,24,.051)
    for a,b in zip(intake,intake[1:]):
        a,b=V(a),V(b); ax=(b-a).normalized()
        for t in [.32,.45,.58,.71]:
            g.turned('Intake bellows','trim_black',a.lerp(b,t),ax,[(0,.046),(.004,.048),(.007,.046)],20)
    pipe=[(-.252,-.76,.715),(-.30,-.655,.752),(-.37,-.601,.815),(-.39,-.636,.84),(-.313,-.79,.842)]
    g.path('Exhaust collector','metal',pipe,.038,24,.052)
    for a,b in zip(pipe,pipe[1:]):
        a,b=V(a),V(b)
        for t in [.30,.72]:
            g.turned('Header weld beads','metal',a.lerp(b,t),b-a,[(0,.0385),(.002,.040),(.005,.0385)],20)
    start=(-.313,-.736,.847); axis=(0,-1,.008)
    g.turned('Stainless silencer','chrome',start,axis,[(0,.045),(.014,.064),(.035,.076),(.245,.077),(.270,.073),(.287,.054),(.291,.033)],48)
    for d in [.049,.223]:
        g.turned('Silencer straps','metal',start,axis,[(d,.078),(d+.004,.080),(d+.014,.080),(d+.017,.078)],48)
        g.path('Silencer mounts','frame_black',[(-.313,-.736-d,.887),(-.323,-.736-d,.939),(-.285,-.736-d,.935)],.009,10,.015)
    end=V(start)+V(axis).normalized()*.312
    rings=[]
    for d,r in [(.28,.032),(.31,.032),(.314,.030),(.314,.025),(.279,.025)]:
        rings.append([tuple(V(start)+V((r*cos(TAU*j/32),-d,r*sin(TAU*j/32)))) for j in range(32)])
    for a,b in zip(rings,rings[1:]):collar(g,'Rolled tailpipe','chrome',a,b)
    g.surface('Silencer outlet recess','trim_black',[(x,y-.020,z) for x,y,z in rings[-1]],[tuple(range(32))])
    g.land['exhaust_exit']=(-.313,-1.050,.847)
    # Coolant sleeve, reservoir, pulleys, hoses and hardware in the open rear bay.
    for idx,(x,z,r) in enumerate([(.106,.57,.051),(.12,.686,.033),(-.048,.582,.039)]):
        g.turned('Accessory pulleys','frame_black',(x,-.95,z),(0,-1,0),[(0,r),(.010,r),(.015,r*.86),(.019,r)],28)
        g.bolt('Pulley hardware',(x,-.972,z),(0,-1,0),.008)
    for s in [-1,1]:
        hose=[(s*.13,-.89,.715),(s*.206,-.938,.725),(s*.228,-.93,.651),(s*.224,-.837,.547),(s*.19,-.755,.527)]
        g.path('Coolant hoses','trim_black',hose,.015,14,.04)
        for k in [0,3]:
            a,b=V(hose[k]),V(hose[k+1])
            g.turned('Hose clips','chrome',a.lerp(b,.3),b-a,[(0,.016),(.006,.016)],16)
        for j in range(4):
            g.bolt('Engine retaining bolts',(s*.127,-1.034,.36+j*.037),(0,-1,0),.0055)
    g.turned('Oil filter','trim_black',(.205,-.83,.574),(.12,-.1,1),[(0,.036),(.009,.040),(.082,.040),(.089,.034)],24)
    g.turned('Filler plug','metal',(.121,-.72,.863),(0,0,1),[(0,.024),(.014,.024),(.019,.021)],12)
