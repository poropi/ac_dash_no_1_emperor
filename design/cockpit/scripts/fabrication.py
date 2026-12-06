"""Closed fabricated parts, in metres; each assembly can carry several finishes."""
from math import sin, cos, pi
from collections import defaultdict
import bpy
import bmesh
from mathutils import Vector as V
from mathutils.geometry import delaunay_2d_cdt

TAU = 2*pi
X, Y, Z = V((1,0,0)), V((0,1,0)), V((0,0,1))


def rounded_rect(w,h,r,n=5):
    path=[]
    for cx,cy,start in [(w/2-r,h/2-r,0),(-w/2+r,h/2-r,90),
                        (-w/2+r,-h/2+r,180),(w/2-r,-h/2+r,270)]:
        for j in range(n+1):
            a=(start+j*90/n)*pi/180
            path.append((cx+r*cos(a),cy+r*sin(a)))
    return path


def circle(r,n=24,cx=0,cy=0):
    return [(cx+r*cos(TAU*i/n),cy+r*sin(TAU*i/n)) for i in range(n)]


def inside(p, poly):
    x,y=p
    a=poly[-1]
    result=False
    for b in poly:
        if (a[1]>y)!=(b[1]>y) and x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:
            result=not result
        a=b
    return result


class Parts:
    def __init__(self, root, materials):
        self.root=root
        self.materials=materials
        self.parts=defaultdict(lambda:[[],[],[],[]])

    def add(self,name,mat,verts,faces,smooth=False):
        v,f,m,s=self.parts[name]
        start=len(v)
        v.extend(tuple(p) for p in verts)
        f.extend([tuple(start+i for i in p) for p in faces])
        m.extend([mat]*len(faces))
        s.extend([smooth]*len(faces))

    def loft(self,name,mat,rings,smooth=False,loop=False):
        n=len(rings[0])
        faces=[]
        for i in range(len(rings) if loop else len(rings)-1):
            k=(i+1)%len(rings)
            faces.extend([(i*n+j,i*n+(j+1)%n,k*n+(j+1)%n,k*n+j) for j in range(n)])
        if not loop:
            faces.extend([tuple(reversed(range(n))),tuple(range((len(rings)-1)*n,len(rings)*n))])
        self.add(name,mat,[p for row in rings for p in row],faces,smooth)
        if not loop:
            self.parts[name][3][-2:]=[False,False]

    def plate(self,name,mat,origin,u,v,outline,depth,holes=()):
        """Constrained triangulation retains true apertures in the cut sheet."""
        u,v=V(u),V(v)
        origin=V(origin)
        normal=u.cross(v).normalized()
        coords=[]; edges=[]
        for loop in [outline,*holes]:
            start=len(coords)
            coords.extend(V(p) for p in loop)
            edges.extend((start+i,start+(i+1)%len(loop)) for i in range(len(loop)))
        pts,_,tris,*_=delaunay_2d_cdt(coords,edges,[],0,1e-8)
        def kept(face):
            pt=sum((pts[i] for i in face),V((0,0)))/len(face)
            return inside(pt,outline) and not any(inside(pt,h) for h in holes)
        top=[tuple(f) for f in tris if kept(f)]
        n=len(pts)
        boundary={}
        for f in top:
            for a,b in zip(f,(*f[1:],f[0])):
                key=tuple(sorted((a,b)))
                if key in boundary: del boundary[key]
                else: boundary[key]=(a,b)
        faces=top+[tuple(n+i for i in reversed(f)) for f in top]
        faces.extend((a,b,n+b,n+a) for a,b in boundary.values())
        self.add(name,mat,[origin+x*u+y*v-normal*d for d in [0,depth] for x,y in pts],faces)

    def box(self,name,mat,center,size,bevel=.003):
        x,y,z=size
        r=min(bevel,x*.22,y*.22,z*.32)
        c=V(center)
        rings=[]
        for dz,inset in [(-z/2,r),(-z/2+r,0),(z/2-r,0),(z/2,r)]:
            rings.append([c+V((a,b,dz)) for a,b in rounded_rect(x-2*inset,y-2*inset,r*.85,3)])
        self.loft(name,mat,rings)

    def tube(self,name,mat,points,radii,n=16):
        points=[V(p) for p in points]
        if isinstance(radii,(float,int)): radii=[radii]*len(points)
        rings=[]
        basis=None
        for i,(p,r) in enumerate(zip(points,radii)):
            axis=(points[min(i+1,len(points)-1)]-points[max(0,i-1)]).normalized()
            if basis is None: basis=axis.cross(Z if abs(axis.z)<.91 else Y).normalized()
            basis=(basis-axis*basis.dot(axis)).normalized()
            cross=axis.cross(basis)
            rings.append([p+r*(basis*cos(TAU*j/n)+cross*sin(TAU*j/n)) for j in range(n)])
        self.loft(name,mat,rings,True)

    def lathe(self,name,mat,origin,axis,profile,n=24):
        axis=V(axis).normalized()
        u=axis.cross(Z if abs(axis.z)<.9 else Y).normalized()
        v=axis.cross(u)
        self.loft(name,mat,[[V(origin)+axis*t+r*(u*cos(TAU*i/n)+v*sin(TAU*i/n)) for i in range(n)] for t,r in profile],True)

    def bolt(self,name,p,axis,r=.004):
        axis=V(axis).normalized()
        self.lathe(name,'satin',p,axis,[(0,r*1.24),(.0008,r*1.24)],12)
        self.lathe(name,'fastener',V(p)+axis*.0008,axis,[(0,r),(.0017,r),(.0021,r*.83)],6)
        self.lathe(name,'recess',V(p)+axis*.0029,axis,[(0,r*.42),(.00009,r*.42)],6)

    def build(self, parents):
        for name,(verts,faces,mats,smooth) in self.parts.items():
            mesh=bpy.data.meshes.new(name)
            mesh.from_pydata(verts,[],faces)
            keys=list(dict.fromkeys(mats))
            for key in keys: mesh.materials.append(self.materials[key])
            for p,m,s in zip(mesh.polygons,mats,smooth):
                p.material_index=keys.index(m); p.use_smooth=s
            bm=bmesh.new(); bm.from_mesh(mesh)
            bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces))
            if name.endswith('perforated pedal') or name in ('Handwheel | drilled spider','Selector | brushed gate plate'):
                sharp=[e for e in bm.edges if e.is_manifold and e.calc_face_angle()>.65]
                bmesh.ops.bevel(bm,geom=sharp,offset=.00065,segments=2,affect='EDGES')
            bm.to_mesh(mesh); bm.free()
            mesh.update()
            uv=mesh.uv_layers.new(name="Surface")
            for p in mesh.polygons:
                axis=max(range(3),key=lambda i:abs(p.normal[i]))
                a,b=[k for k in range(3) if k!=axis]
                for li in p.loop_indices:
                    co=mesh.vertices[mesh.loops[li].vertex_index].co
                    uv.data[li].uv=(co[a]*12,co[b]*12)
            ob=bpy.data.objects.new(name,mesh)
            bpy.context.scene.collection.objects.link(ob)
            ob.parent=parents.get(name,self.root)
        return self.parts
