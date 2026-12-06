"""Occupied bucket and webbing, fitted to the evaluated world-space driver."""
from math import cos, sin, radians
import bpy
import numpy as np
from mathutils import Vector as V
from clearance import Surface
from fabrication import X, Y, Z, rounded_rect

# Sagittal upholstery design stations relative to the 04b hip. The fifth
# column gives the direction of compression forward of vertical (degrees).
# Densified stations retain the cut-and-sewn transverse panel breaks.
#       Y       Z     half width  bolster   normal
PROFILE = (
    (.405,.627,.182,.022,0), (.382,.606,.199,.028,0),
    (.295,.550,.206,.050,0), (.224,.522,.209,.060,0),
    (.158,.511,.210,.065,0), (.115,.517,.208,.069,12),
    (.073,.534,.204,.064,34), (.035,.566,.202,.059,55),
    (.008,.621,.203,.066,69), (-.021,.708,.210,.072,67),
    (-.082,.813,.219,.061,59), (-.149,.910,.224,.044,59),
    (-.160,.980,.230,.036,79), (-.175,1.030,.213,.031,81),
    (-.182,1.069,.179,.021,82), (-.249,1.107,.138,.014,61),
    (-.281,1.152,.115,.011,80), (-.286,1.215,.113,.012,88),
    (-.280,1.235,.097,.008,90))
COLUMNS = np.array([-1,-.94,-.72,-.58,-.42,-.22,0,.22,.42,.58,.72,.94,1])
from tub import PAN


def closed_grid(g, name, material, top, bottom, holes=()):
    """A pair of matching grids with bound outside edges and optional real slots."""
    rows, cols = len(top),len(top[0])
    count=rows*cols
    faces=[]
    boundary={}
    for i in range(rows-1):
        for j in range(cols-1):
            if (i,j) in holes: continue
            k=i*cols+j
            face=(k,k+1,k+1+cols,k+cols)
            faces.extend([face,tuple(count+v for v in reversed(face))])
            for a,b in zip(face,(*face[1:],face[0])):
                if (b,a) in boundary: del boundary[b,a]
                else: boundary[a,b]=True
    faces.extend((a,b,b+count,a+count) for a,b in boundary)
    g.add(name,material,[p for grid in (top,bottom) for row in grid for p in row],faces,True)


def support_pan(g, body, heads, hip):
    # A 4 mm moulded shell carries removable 18–23 mm closed-cell pads.
    # Fit the loaded surface in the local compression direction. Use actual
    # cloth and helmet triangles for the depth stops, including seam ridges.
    shift = hip - V((0,.170,.5755))
    stations = [np.array(PROFILE[0])]
    knots = [0]
    for a,b in zip(PROFILE,PROFILE[1:]):
        a,b = np.array(a),np.array(b)
        n = max(1,int(np.ceil(np.linalg.norm(b[:2]-a[:2])/.042)))
        stations.extend(a+(b-a)*i/n for i in range(1,n+1))
        knots.append(len(stations)-1)

    normals=[]; skin=[]; shell=[]; bottom=[]
    for row,(y,z,width,bolster,angle) in enumerate(stations):
        n=V((0,sin(radians(angle)),cos(radians(angle))))
        tangent=X.cross(n)
        normals.append(n)
        crest=[]; inside=[]; outside=[]
        for q in COLUMNS:
            crown=bolster*max(0.,(abs(q)-.44)/.56)**1.20
            base=V((q*width,y,z))+shift+n*crown
            cap=0.
            for dx in (-.010,0,.010):
                for ds in (-.008,0,.008):
                    off=X*dx+tangent*ds
                    hit=body.ray_cast(base+off-n*.24,n,.36)[0]
                    if hit is not None:
                        cap=min(cap,(hit-base-off).dot(n)-.003)
                    if z>1.02:
                        for head in heads:
                            # The spherical rear of the helmet extends toward
                            # the shoulders in the next row as well.
                            h=head.ray_cast(base+off-n*.24,n,.42)[0]
                            if h is not None: cap=min(cap,(h-base-off).dot(n)-.030)
            upper=base+n*cap
            foam=.018 if row<=knots[7] else .023
            # The peripheral rolls are part of the trimmed shell and meet the
            # removable pad at a rebated ledge.
            inset=max(0,min(1,(.84-abs(q))/.12))
            depth=.0025+(foam-.0025)*inset
            inner=upper-n*depth
            outer=inner-n*.004
            crest.append(upper);inside.append(inner);outside.append(outer)
        skin.append(crest);shell.append(inside);bottom.append(outside)
    slot_rows=range(knots[12],knots[13])
    slot_cols=[j for j in range(len(COLUMNS)-1) if .40<abs((COLUMNS[j]+COLUMNS[j+1])/2)<.70]
    holes={(i,j) for i in slot_rows for j in slot_cols}
    closed_grid(g,'Bucket | upholstered shell','composite',shell,bottom,holes)
    materials=g.parts['Bucket | upholstered shell'][2]
    k=0
    for i in range(len(shell)-1):
        for j in range(len(COLUMNS)-1):
            if (i,j) in holes: continue
            if abs((COLUMNS[j]+COLUMNS[j+1])*.5)>.72: materials[k]='cloth'
            k+=2
    for side in (-1,1):
        j=1 if side<0 else -2
        welt=[r[j]+n*.0014 for r,n in zip(shell,normals)]
        g.tube('Bucket | bound seams','piping',welt,.0014,6)
        a,b=slot_rows.start,slot_rows.stop
        js=[j for j in slot_cols if COLUMNS[j]*side>0]
        c,d=min(js),max(js)+1
        outline=([shell[a][j] for j in range(c,d+1)]+[shell[i][d] for i in range(a+1,b+1)]
                 +[shell[b][j] for j in range(d-1,c-1,-1)]+[shell[i][c] for i in range(b-1,a-1,-1)])
        g.tube('Shoulder slot surrounds','rubber',outline+[outline[0]],.0022,6)

    bands=(('thigh',0,3),('pelvis',3,7),('lumbar',7,10),('thoracic',10,12),
           ('headrest',14,len(PROFILE)-1))
    for label,a,b in bands:
        top=[]; under=[]
        for i in range(knots[a],knots[b]+1):
            surface=[]; lower=[]
            # A small stitched turn-down makes the transition between the
            # individual cushions readable without cutting through the shell.
            seam=i in (knots[a],knots[b])
            for j in range(2,len(COLUMNS)-2):
                turn=(.004 if seam else 0)+(.005 if j in (2,len(COLUMNS)-3) else 0)
                surface.append(skin[i][j]-normals[i]*turn)
                lower.append(shell[i][j]+normals[i]*.0001)
            top.append(surface);under.append(lower)
        # A broad pad triangle can bridge a narrow hollow between the cast rays.
        # Dress only the points touching the garment and keep the hard shell fixed.
        from mathutils.bvhtree import BVHTree
        columns=len(top[0])
        tris=[face for i in range(len(top)-1) for j in range(columns-1)
              for k in (i*columns+j,)
              for face in ((k,k+1,k+columns),(k+1,k+columns+1,k+columns),
                           (k,k+1,k+columns+1),(k,k+columns+1,k+columns))]
        for step in range(14):
            surface=BVHTree.FromPolygons([v for row in top for v in row],tris,all_triangles=True)
            touching=surface.overlap(body)
            if not touching: break
            for k in {v for idx,_ in touching for v in tris[idx]}:
                i,j=divmod(k,columns)
                top[i][j]-=normals[knots[a]+i]*.0005
        else:
            raise ValueError(f'{label}: cushion still crosses the suit after dressing')
        closed_grid(g,'Bucket | '+label+' cushion','cloth',top,under)

    for side in (-1,1):
        x=side*.180
        g.box('Bucket | sliding runners','gunmetal',(x+shift.x,.202+shift.y,PAN+.006),
              (.022,.347,.010),.002)
        for y in (.069,.338):
            g.box('Bucket | runner shoes','fastener',(x,y+shift.y,PAN+.002),
                  (.036,.042,.004),.001)
            g.bolt('Bucket | runner bolts',(x+side*.006,y+shift.y,PAN+.012),Z,.004)
            i=min(range(len(stations)),key=lambda k:abs(stations[k][0]-y))
            xmount=shell[i][1 if side<0 else -2]
            g.plate('Bucket | side mounts','composite',(x,0,0),Y,Z,
                    [(y+shift.y-.022,PAN+.009),(y+shift.y+.022,PAN+.009),
                     (xmount.y+.014,xmount.z-.004),(xmount.y-.014,xmount.z-.004)],.004)
    return skin[knots[7]][len(COLUMNS)//2]-normals[knots[7]]*.004


def fitted_webbing(g, body, rig, lap_body):
    def joint(name): return rig.matrix_world@rig.pose.bones['DRIVER:RIG_'+name].head
    shoulder=(joint('Arm_L')+joint('Arm_R'))*.5
    hip=joint('Hips')
    # Longitudinal coordinates run down the seated torso towards the lap.
    t=(hip-shoulder).normalized()
    t.x=0; t.normalize()
    n=X.cross(t).normalized()
    if n.z<0: n.negate()
    def hit(origin,direction,mesh=None,allowance=True):
        p,_,_,_=(mesh or body).ray_cast(origin+direction*.32,-direction,.65)
        if p is None: raise ValueError(f'Belt pattern misses suit at {tuple(origin)} along {tuple(direction)}')
        if not allowance: return p
        # Survey the neighbourhood across the panel seams. A ray through a
        # narrow valley would otherwise pull a flat triangle through its lip.
        tangent=direction.cross(X if abs(direction.x)<.8 else t).normalized()
        side=tangent.cross(direction)
        advance=0.
        for a,b in ((0,0),(-.003,0),(.003,0),(0,-.003),(0,.003)):
            off=tangent*a+side*b
            near=body.ray_cast(p+off+direction*.015,-direction,.025)[0]
            if near is not None: advance=max(advance,(near-p).dot(direction))
        return p+direction*advance
    buckle_axis=shoulder.lerp(hip,.768)
    shoulder_track=.081
    # Each row is projected at several points across the actual width, so the
    # ribbon can twist over shoulder and hip without a straight chord through cloth.
    def strap(name, rows):
        top=[]; bottom=[]
        for rr in rows:
            upper=[]; lower=[]
            for base,normal in rr:
                lower.append(base+normal*.0041); upper.append(base+normal*.0047)
            top.append(upper); bottom.append(lower)
        closed_grid(g,name,'webbing',top,bottom)
        # Check both diagonals: mesh triangulation can choose either one at a
        # non-planar fold. Lift only vertices of cells that still cross the suit.
        from mathutils.bvhtree import BVHTree
        vertices,quads,_,_=g.parts[name]
        triangles=[]
        for a,b,c,d in quads:
            triangles.extend(((a,b,c),(a,c,d),(a,b,d),(b,c,d)))
        directions=[normal for rr in rows for _,normal in rr]*2
        for _ in range(16):
            patch=BVHTree.FromPolygons(vertices,triangles,all_triangles=True)
            contact=patch.overlap(body)
            if not contact: break
            lifted={v for a,_ in contact for v in triangles[a]}
            # Keep the webbing thickness through the local adjustment.
            layer=len(vertices)//2
            for index in {v%layer for v in lifted}:
                for v in (index,index+layer):
                    vertices[v]=tuple(V(vertices[v])+directions[v]*.0005)
        else:
            raise ValueError(f'Webbing cannot clear the panel seam: {name}')
        # Contrasting woven edge finish in the outermost strips, same physical cloth.
        faces=g.parts[name][2]
        cols=len(rows[0])
        for i in range(len(rows)-1):
            for j in (0,cols-2):
                faces[(i*(cols-1)+j)*2]='red_edge'
    def slider(name, rows, index):
        # A three-bar slide is folded to the local webbing plane. The two true
        # slots expose the red weave and the middle bar sits over the strap.
        a=rows[index]
        direction=(rows[index+1][2][0]-rows[index-1][2][0]).normalized()
        across=(a[-1][0]-a[0][0]).normalized()
        face=across.cross(direction).normalized()
        if face.dot(a[2][1])<0: face.negate()
        along=face.cross(across)
        center=a[2][0]+a[2][1]*.0064
        def rect(w,h,y=0):
            return [(-w/2,-h/2+y),(w/2,-h/2+y),(w/2,h/2+y),(-w/2,h/2+y)]
        begin=len(g.parts[name][0])
        g.plate(name,'satin',(0,0,0),X,Y,rect(.041,.014),.0010,
                [rect(.036,.004,-.0035),rect(.036,.004,.0035)])
        vertices=g.parts[name][0]
        for i in range(begin,len(vertices)):
            x,y,z=vertices[i]
            # Keep the pressed metal close to the cloth's curvature.
            plane=center+across*x+along*y
            skin=body.ray_cast(plane+face*.011,-face,.04)[0]
            if skin is None: raise ValueError('No suit below harness slide')
            vertices[i]=tuple(skin+face*(.0066+z))

    def anchorage(rows,strap_name):
        # A bolted clevis bridges the last webbing bar to the structural pan.
        # Its flat legs travel outward from the dressed driver's surface.
        from mathutils.bvhtree import BVHTree
        verts,faces,*_=g.parts['Bucket | upholstered shell']
        shell=BVHTree.FromPolygons(verts,faces)
        row=rows[0]
        center,normal=row[2]
        center=center+normal*.0047
        side=(row[-1][0]-row[0][0]).normalized()
        candidates=(normal, (normal-Z*.75).normalized(), (normal-Z*2).normalized(),
                    (normal+V((0,-.7,-.3))).normalized(), -Z)
        for axis in candidates:
            foot=shell.ray_cast(center,axis,.20)[0]
            if foot is not None: break
        if foot is None: raise ValueError('Harness mount misses the bucket')
        span=foot-center
        tangent=span.normalized()
        wide=(side-tangent*side.dot(tangent)).normalized()
        depth=tangent.cross(wide).normalized()
        # The front edge is stamped to the *finished* webbing face. This
        # captures the crown across the strap; a straight chord would cut the
        # shoulder, and offsetting the whole bar would leave a visible gap.
        strap_edge=g.parts[strap_name][0]
        roots=[V(strap_edge[i]) for i in (1,2,3)]
        rings=[]
        for along,width in ((0,.010),(.13,.010),(.83,.008),(1.,.012)):
            centreline=[p.lerp(foot+wide*(j-1)*width,along) for j,p in enumerate(roots)]
            local_normal=normal.lerp(depth if depth.dot(normal)>0 else -depth,along).normalized()
            rings.append([p-local_normal*.0002 for p in centreline]
                         +[p+local_normal*.0015 for p in reversed(centreline)])
        g.loft('Bucket | belt mount plates','gunmetal',rings)
        g.lathe('Bucket | belt mount plates','satin',foot-tangent*.0022,-tangent,
                [(0,.004),(.0015,.004)],8)

    across=(-.5,-.25,0,.25,.5)
    for s in (-1,1):
        side='L' if s<0 else 'R'
        rows=[]
        # Wrap from the back of the shoulder over its crest to the chest.
        for angle in sorted(set(np.linspace(-157,0,24)) | set(np.linspace(-38,-16,10))):
            a=radians(float(angle))
            normal=n*cos(a)+t*sin(a)
            line=[]
            for q in across:
                origin=shoulder+X*(s*shoulder_track+q*.039)
                line.append((hit(origin,normal),normal))
            rows.append(line)
        for u in np.linspace(0,1,45)[1:]:
            v=float(u); location=shoulder.lerp(buckle_axis,v)
            line=[]
            for q in across:
                # The webbing folds down to a narrower tongue as it enters
                # the outer edge of the release. The two ends stay apart.
                width=.039-.017*max(0.,(v-.75)/.25)
                x=s*(shoulder_track*(1-v)+.018*v+.012*sin(np.pi*v))+q*width
                line.append((hit(location+X*x,n),n))
            rows.append(line)
        strap('Harness | shoulder '+side,rows)
        slider('Harness | shoulder adjusters',rows,len(rows)-19)
        anchorage(rows,'Harness | shoulder '+side)
        rows=[]
        for angle in sorted(set(np.linspace(104,6,30)) | set(np.linspace(34,20,6)),reverse=True):
            a=radians(float(angle))
            normal=n*cos(a)+s*X*sin(a)
            line=[]
            for q in across:
                origin=buckle_axis+t*(q*.042-.020*sin(a))
                line.append((hit(origin,normal,lap_body),normal))
            rows.append(line)
        strap('Harness | lap '+side,rows)
        slider('Harness | lap adjusters',rows,26)
        anchorage(rows,'Harness | lap '+side)
    # Fit a rigid release tangent to the abdomen. Survey its circular footprint
    # first so the flat bottom clears the folds without warping the metal cap.
    # A small upward cant exposes the release face when seen from the eyes.
    # Seat its back against the highest cloth point under the whole 52 mm disk.
    face=V((0,cos(radians(40)),sin(radians(40))))
    u=X;v=face.cross(u)
    centre_skin=hit(buckle_axis,n,allowance=False)
    max_lift=0.
    for radius in np.linspace(0.,.026,8):
        for a in np.linspace(0,2*np.pi,48,endpoint=False):
            site=centre_skin+float(radius)*(u*cos(a)+v*sin(a))
            contact=body.ray_cast(site+face*.060,-face,.120)[0]
            if contact is not None: max_lift=max(max_lift,(contact-site).dot(face))
    center=centre_skin+face*(max_lift+.0007)
    g.lathe('Harness | rotary buckle','gunmetal',center,face,
            [(0,.0245),(.0009,.026),(.0022,.026),(.0027,.0245)],32)
    g.lathe('Harness | rotary buckle','satin',center+face*.0026,face,
            [(0,.0238),(.0006,.0238),(.0010,.0226)],32)
    g.plate('Harness | thumb release','fastener',center+face*.0044,u,v,
            rounded_rect(.031,.006,.002,2),.0012)
    for s in (-1,1):
        outline=rounded_rect(.017,.013,.002,2)
        def tongue(x,y,lift):
            origin=buckle_axis+X*x+t*y
            return hit(origin,n,allowance=False)+n*lift
        g.loft('Harness | latch tongues','satin',[[tongue(s*.027+x,y,h) for x,y in outline]
                                                  for h in (.0049,.0061)])


def fitted_seat(g, body, rig, helmet, visor):
    deps=bpy.context.evaluated_depsgraph_get()
    dressed=Surface(body,deps)
    skin=dressed.bvh
    # An outward ray through the lap can also cross a sleeve raised to the
    # steering wheel. Project the lap belt onto the waist and upper trouser panels.
    from mathutils.bvhtree import BVHTree
    waist_groups={g.index for g in body.vertex_groups if g.name.split(':')[-1] in
                  ('RIG_Hips','RIG_Cest','RIG_Leg_L','RIG_Leg_R')}
    eligible=np.asarray([any(gr.group in waist_groups and gr.weight>.35 for gr in v.groups)
                         for v in body.data.vertices])
    waist_faces=dressed.indices[eligible[dressed.indices].all(axis=1)]
    lap=BVHTree.FromPolygons(dressed.points.tolist(),waist_faces.tolist(),all_triangles=True)
    heads=[Surface(o,deps).bvh for o in (helmet,visor)]
    hip=rig.matrix_world@rig.pose.bones['DRIVER:RIG_Hips'].head
    datum=support_pan(g,skin,heads,hip)
    fitted_webbing(g,skin,rig,lap)
    return datum
