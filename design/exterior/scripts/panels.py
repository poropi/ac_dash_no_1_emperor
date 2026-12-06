"""Formed panels. Develop triangular strips across shared edges at actual scale."""
import json
import math
import subprocess
from mathutils import Vector as V
import bpy
from coachwork import collar, TAU, cos, sin

class Panels:
    def __init__(self,g):
        self.g=g
        self.charts=[]

    def strip(self, name, label, family, rows, outward):
        points=[tuple(p) for row in rows for p in row]
        faces=[]
        for i in range(0,len(points)-2,2):
            faces.extend([(i,i+1,i+2),(i+1,i+3,i+2)])
        self.add(name,label,family,points,faces,outward)

    def polygon(self,name,label,family,points,outward):
        from mathutils.geometry import tessellate_polygon
        faces=tessellate_polygon([[V(p) for p in points]])
        self.add(name,label,family,points,faces,outward)

    def add(self,name,label,family,points,faces,outward):
        from mathutils import Vector
        pt=[V(p) for p in points]
        faces=[list(f) for f in faces]
        n=(pt[faces[0][1]]-pt[faces[0][0]]).cross(pt[faces[0][2]]-pt[faces[0][0]])
        if n.dot(V(outward))<0:
            faces=[list(reversed(f)) for f in faces]
        # Unfold along the strip/polygon dual tree. The new triangle occupies
        # the opposite side of its shared edge from the already laid triangle.
        a,b,c=faces[0]
        ref=(pt[b]-pt[a]).normalized()
        perp=(pt[c]-pt[a])-ref*(pt[c]-pt[a]).dot(ref)
        perp.normalize()
        q={i:Vector(((pt[i]-pt[a]).dot(ref),(pt[i]-pt[a]).dot(perp))) for i in (a,b,c)}
        done={0}
        while len(done)<len(faces):
            before=len(done)
            for j,tri in enumerate(faces):
                if j in done:continue
                for h in list(done):
                    shared=set(tri)&set(faces[h])
                    if len(shared)!=2:continue
                    a,b=sorted(shared)
                    c=next(k for k in tri if k not in shared)
                    other=next(k for k in faces[h] if k not in shared)
                    d=(q[b]-q[a]).normalized()
                    normal=Vector((-d.y,d.x))
                    if (q[other]-q[a]).dot(normal)>0:normal.negate()
                    x=(pt[c]-pt[a]).dot((pt[b]-pt[a]).normalized())
                    height=math.sqrt(max(0,(pt[c]-pt[a]).length_squared-x*x))
                    q[c]=q[a]+d*x+normal*height
                    done.add(j)
                    break
            if before==len(done):raise ValueError(name)
        # Rotate the whole development onto its longest principal side to pack it.
        longest=max(((i,j) for i in q for j in q),key=lambda pair:(q[pair[0]]-q[pair[1]]).length)
        angle=math.atan2((q[longest[1]]-q[longest[0]]).y,(q[longest[1]]-q[longest[0]]).x)
        # Prefer aligned cross-car or fore-aft axes on large straight panels.
        if family in ('hood','deck','blade','cheek','flank','fin'):
            k=max(range(len(points)),key=lambda i:pt[i].y)
            h=min(range(len(points)),key=lambda i:abs(pt[i].x-pt[k].x)*.45+pt[i].y)
            if family=='blade': k,h=0,1
            delta=q[h]-q[k]
            if delta.length>.03:angle=math.atan2(delta.y,delta.x)
        e=Vector((math.cos(angle),math.sin(angle)))
        f=Vector((-e.y,e.x))
        flat=[(q[i].dot(e),q[i].dot(f)) for i in range(len(points))]
        mins=[min(p[k] for p in flat) for k in (0,1)]
        flat=[(u-mins[0],v-mins[1]) for u,v in flat]
        self.charts.append(dict(name=name,label=label,kind=family,xyz=points,faces=faces,uv=flat))

    def finish(self,out,python):
        charts=self.charts
        # Guillotine-free shelf packing with metric padding and one common scale.
        for c in charts:
            c['w']=max(p[0] for p in c['uv'])
            c['h']=max(p[1] for p in c['uv'])
        pad=.022
        order=sorted(charts,key=lambda c:-c['h'])
        def pack(size):
            x=y=pad; row=0
            for c in order:
                if x+c['w']+pad>size:x=pad;y+=row+pad;row=0
                c['offset']=(x,y)
                x+=c['w']+pad;row=max(row,c['h'])
            return y+row+pad<=size
        size=max(c['w'] for c in charts)+pad*2
        while not pack(size):size+=.025
        for c in charts:
            x,y=c['offset']
            uv=[((x+u)/size,(y+v)/size) for u,v in c['uv']]
            c['uv']=uv
            m=bpy.data.meshes.new(c['name'])
            m.from_pydata(c['xyz'],[],c['faces'])
            m.materials.append(self.g.mats['paint'])
            tex=m.uv_layers.new(name='PaintAtlas')
            for lp in m.loops:tex.data[lp.index].uv=uv[lp.vertex_index]
            obj=bpy.data.objects.new(c['name'],m)
            bpy.context.collection.objects.link(obj)
            obj.parent=self.g.root
        subprocess.run([python, '-B', str(out/'scripts'/'paint_atlas.py'), str(out)],
                       input=json.dumps(charts), text=True, check=True)


def build_panels(g):
    p=Panels(g)
    # y, crown half-width and height, shoulder half-width and height,
    # lower return half-width and height. Narrow prow opens into full-width cowl.
    nose=[(1.428,.106,.349,.126,.333,.119,.296),
          (1.350,.123,.433,.147,.412,.136,.329),
          (1.288,.138,.499,.161,.481,.146,.378),
          (1.06,.163,.594,.192,.575,.175,.435),
          (.923,.183,.655,.226,.630,.193,.462),
          (.735,.240,.722,.325,.684,.297,.495),
          (.602,.299,.774,.375,.748,.361,.526)]
    p.strip('Bonnet centre','ノーズ上面','hood',[[(-w,y,z),(w,y,z)] for y,w,z,*_ in nose],(0,.55,1))
    for s,suf,jp in [(-1,'L','左'),(1,'R','右')]:
        p.strip('Bonnet shoulder '+suf,'ノーズ肩・'+jp,'cheek',[[(s*w,y,z),(s*wo,y,zo)] for y,w,z,wo,zo,wb,zb in nose],(s*.5,0,1))
        p.strip('Bonnet return '+suf,'ノーズ折返し・'+jp,'cheek',[[(s*wo,y,zo),(s*wb,y,zb)] for y,w,z,wo,zo,wb,zb in nose],(s,0,.1))
        for idx in [1,2,4,6]:
            y,w,z,wo,zo,wb,zb=nose[idx]
            g.bolt('Bonnet dzus buttons',(s*(w-.010),y,z+.0006),(0,.39,.92),.0048)
    p.polygon('Nose chin','ノーズ前縁','cheek',[(-.106,1.428,.349),(.106,1.428,.349),(.126,1.428,.333),(.119,1.428,.296),(-.119,1.428,.296),(-.126,1.428,.333)],(0,1,0))
    # The shallow arch in the forward body sill clears the back of the front wheel.
    for s,suf,jp in [(-1,'L','左'),(1,'R','右')]:
        # Skin lies on a raked plane. A separate folded top rail connects it to the window seal.
        def panel(y,z):
            flare=max(0,-y-.035)*.19
            return (s*(.445-.116*(z-.40)+flare),y,z)
        yz=[(.727,.583),(.657,.696),(.569,.751),(-.13,.757),(-.434,.822),(-.504,.805),(-.529,.694),(-.533,.515),(-.514,.370),(-.480,.347),(.528,.347),(.56,.42),(.62,.488)]
        verts=[panel(y,z) for y,z in yz]
        # Both halves are planar; a shared hinge lets the aft half flare around the engine.
        cut=-.035
        halves=[[],[]]
        for a,b in zip(yz,yz[1:]+yz[:1]):
            group=int(a[0]<cut)
            halves[group].append(a)
            if group!=int(b[0]<cut):
                t=(cut-a[0])/(b[0]-a[0])
                mid=(cut,a[1]+(b[1]-a[1])*t)
                halves[group].append(mid);halves[1-group].append(mid)
        from mathutils.geometry import tessellate_polygon
        skin=[];indices=[]
        for half in halves:
            local=[]
            for y,z in half:
                at=panel(y,z)
                if at not in skin:skin.append(at)
                local.append(skin.index(at))
            indices.extend(tuple(local[k] for k in face) for face in tessellate_polygon([[V(skin[k]) for k in local]]))
        p.add('Side shell '+suf,jp+'側面','flank',skin,indices,(s,0,.14))
        g.land['side_sill_aft_'+suf]=panel(-.514,.370)
        # Inner GRP backing and turned rear edge cover the print on the inside of the shell.
        liner=[(x-s*.010,y,z) for x,y,z in skin]
        g.surface('Side shell inner faces','trim_black',liner,[tuple(reversed(f)) for f in indices])
        wrapped=[panel(y,z) for y,z in yz[4:10]]
        inner=[(s*.335,y+.025,z-.004) for x,y,z in wrapped]
        for j in range(len(wrapped)-1):
            g.surface('Side shell rear returns','plastic_white',[wrapped[j],wrapped[j+1],inner[j+1],inner[j]],[(0,1,2,3)])
        # Return of GRP panel turns into the wells, with a narrow dark parting seam.
        back=[(x-s*.010,y,z) for x,y,z in verts]
        collar(g,'Side shell folded lips','plastic_white',verts,back)
        for y,z in [(.634,.661),(.553,.736),(.33,.745),(.05,.746),(-.17,.761),(-.403,.80),(-.476,.789),(-.514,.685),(-.514,.528),(-.49,.373),(.51,.368),(.12,.361),(-.28,.361)]:
            g.bolt('Side shell dzus buttons',panel(y,z),(s,0,.116),.0045)
        seam=[(.538,.432),(.39,.437),(.095,.443),(-.167,.449),(-.519,.465)]
        g.path('Side panel joints','trim_black',[V(panel(y,z))+V((s*.0008,0,0)) for y,z in seam],.0014,6)
        for y,z in [(.486,.406),(.38,.41),(.081,.415),(-.155,.423),(-.485,.434)]:
            g.bolt('Side shell dzus buttons',panel(y,z),(s,0,.116),.0036)
        # Three sunk diagonal louvres, with a rolled upper lip and recessed dark slit.
        for j in range(3):
            y=-.285-j*.078
            outline=[(y,.387),(y-.030,.387),(y-.079,.446),(y-.049,.446)]
            f=[V(panel(a,b))+V((s*.0013,0,0)) for a,b in outline]
            g.surface('Sill extractor apertures','trim_black',f,[(0,1,2,3)])
            g.path('Pressed vent lips','metal',[f[1]+V((s*.003,0,0)),f[2]+V((s*.003,0,0)),f[3]],.0025,7)
        p.strip('Scuttle shelf '+suf,'上面・'+jp,'deck',[
            [(s*.299,.602,.774),panel(.569,.751)],
            [(s*.355,.556,.756),panel(.49,.751)],
            [(s*.376,-.118,.748),panel(-.13,.757)],
            [(s*.334,-.44,.792),panel(-.434,.822)],
            [(s*.330,-.511,.79),panel(-.504,.805)]],(0,0,1))
        # Widening front side blister blends the lower cowl into the side shell.
        p.polygon('Front cheek infill '+suf,'前フェアリング・'+jp,'cheek',[
            (s*.325,.735,.684),(s*.375,.602,.748),panel(.569,.751),panel(.657,.696),panel(.727,.583),(s*.297,.735,.495)],(s,.6,.4))
    bridge=[]
    for i in range(13):
        t=-1+2*i/12
        bridge.append([(.299*t,.602,.774),(.358*t,.625-.062*t*t-.025,.773-.014*t*t-.009)])
    p.strip('Scuttle bridge','前窓下の上面','deck',bridge,(0,0,1))
    # The removable engine cover follows the crown seal and flares out to the
    # wing leading edge. Its turned sides carry on under the end fences. The
    # engine bay remains open below the sill and at the tail.
    # station: y, half width, ridge, shoulder, turned-down edge, lower lip
    cowling=[(-.128,.278,1.083,1.069,1.058,1.037),
             (-.150,.297,1.104,1.102,1.093,1.032),
             (-.176,.318,1.100,1.096,1.084,1.024),
             (-.225,.369,1.090,1.081,1.068,1.012),
             (-.333,.439,1.088,1.080,1.069,.995),
             (-.434,.484,1.078,1.078,1.078,.994)]
    for s,suf,jp in [(-1,'L','左'),(1,'R','右')]:
        sections=[[(0,y,zc),(s*w*.75,y,zs),(s*w,y,ze)] for y,w,zc,zs,ze,zb in cowling]
        for j,desc in enumerate(['天面','肩']):
            p.strip('Engine cowl '+('crown ' if j==0 else 'shoulder ')+suf,
                    '後部カウル'+desc+'・'+jp,'cowl',[row[j:j+2] for row in sections],(0,0,1))
        sides=[[(s*w,y,ze),(s*(w-.006),y,zb)] for y,w,zc,zs,ze,zb in cowling]
        # Fold back under the wing, with the exhaust, frame and rear of the
        # cylinder head exposed below. No second skin on the wing's top face.
        sides += [[(s*.482,y,zt),(s*.478,y,zb)] for y,zt,zb in
                  [(-.52,1.068,.987),(-.72,1.071,.986),(-.90,1.074,.999),(-1.068,1.068,1.024)]]
        p.strip('Engine cowl side '+suf,'後部カウル側面・'+jp,'cowl',sides,(s,0,0))
        lips=[[row[1],(row[1][0]-s*.014,row[1][1],row[1][2]+.004)] for row in sides]
        g.surface('Cowl return flanges','plastic_white',[pt for row in lips for pt in row],
                  [(i,i+1,i+3,i+2) for i in range(0,2*(len(lips)-1),2)])
        for i in (1,3):
            g.bolt('Engine cover fasteners',sections[i][1],(0,0,1),.0038)
    # Rear wing, rounded airfoil leading edge and thicker upswept trailing flange.
    w=.484
    profile=[(-.449,1.067),(-.434,1.078),(-.448,1.091),(-.495,1.102),(-.611,1.122),(-.84,1.188),(-1.073,1.165),(-1.084,1.158),(-1.082,1.068),(-.862,1.079),(-.624,1.077),(-.485,1.061)]
    p.strip('Mainplane upper skin','ウイング上面','blade',[[(-w,y,z),(w,y,z)] for y,z in profile[1:7]],(0,.1,1))
    underside=profile[6:]+profile[:2]
    g.surface('Mainplane lower skin','plastic_white',[(x,y,z) for y,z in underside for x in [-w,w]],[(i,i+1,i+3,i+2) for i in range(0,(len(underside)-1)*2,2)])
    for s,suf,jp in [(-1,'L','左'),(1,'R','右')]:
        x=s*.493
        outline=[(-.223,1.045),(-.231,1.064),(-.503,1.141),(-.616,1.249),(-1.075,1.394),(-1.091,1.400),(-1.105,1.393),(-1.225,1.254),(-1.225,1.236),(-1.074,1.035),(-1.053,1.019),(-.687,1.012),(-.329,1.021),(-.236,1.027)]
        ext=[(x,y,z) for y,z in outline]
        ins=[(x-s*.014,y,z) for y,z in outline]
        p.polygon('End fence outside '+suf,'翼端板外・'+jp,'fin',ext,(s,0,0))
        g.surface('Wing fence liners','plastic_white',ins,[tuple(range(len(ins)))])
        collar(g,'Wing fence edge','plastic_white',ext,ins)
        for y,z in [(-.257,1.044),(-.575,1.045),(-.828,1.037),(-1.047,1.045),(-1.196,1.242)]:
            g.bolt('Wing fence screws',(x,y,z),(s,0,0),.005)
        g.land['wing_peak_'+suf]=(x,-1.091,1.400)
        g.land['wing_nose_'+suf]=(x,-.223,1.045)
        for y,z in [(-.517,1.105),(-.84,1.188),(-1.031,1.170)]:
            g.bolt('Wing skin fasteners',(s*.46,y,z+.001),(0,.12,1),.004)
        g.box('Wing saddle plates','metal',(s*.225,-.845,1.108),(.072,.128,.012),.005)
        g.box('Wing stay clevises','metal',(s*.225,-.845,1.069),(.057,.030,.078),.005)
        plate=[(s*.263,-.944,1.085),(s*.196,-.944,1.085),(s*.192,-.898,.900),(s*.252,-.895,.895)]
        g.loft('Rear wing hanger plates','metal',[plate,[(x,y+.009,z) for x,y,z in plate]])
        for x,z,y in [(s*.232,1.068,-.944),(s*.221,.918,-.902)]:
            g.bolt('Wing stay bolts',(x,y,z),(0,-1,.06),.009)
        for z in [1.047,1.078]:
            g.bolt('Wing stay bolts',(s*.225,-.861,z),(0,-1,0),.006)
    return p
