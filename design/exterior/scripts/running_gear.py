"""Build the four unsprung assemblies in the measured Blender coordinate system."""
from math import cos, sin, pi, atan2

import bmesh
import bpy
from mathutils import Matrix, Vector
from mathutils.geometry import tessellate_polygon

UPPER_SEAT_OFFSET = .072
LOWER_SEAT_OFFSET = .032
TAU = 2 * pi
X, Y, Z = (Vector(a) for a in ((1, 0, 0), (0, 1, 0), (0, 0, 1)))


class Parts:
    """Mesh patches collected in world coordinates, committed in their pivot's frame."""

    def __init__(self):
        self.vertices = []
        self.faces = []
        self.smooth = []

    def ring(self, points):
        start = len(self.vertices)
        self.vertices.extend(points)
        return list(range(start, len(self.vertices)))

    def face(self, loop, smooth=False):
        self.faces.append(loop)
        self.smooth.append(smooth)

    def bridge(self, a, b, smooth=False):
        for j, idx in enumerate(a):
            nxt = (j + 1) % len(a)
            self.face((idx, a[nxt], b[nxt], b[j]), smooth)

    def profile(self, origin, direction, stations, sides=16, closed=False, smooth=True):
        """Lathe a radius profile. Numeric station coordinates are in metres."""
        axis = Vector(direction).normalized()
        u = Y if abs(axis.dot(Y)) < 0.95 else Z
        u = (u - axis * axis.dot(u)).normalized()
        v = axis.cross(u)
        rings = []
        for s, radius in stations:
            centre = origin + axis * s
            rings.append(self.ring([centre + radius * (u*cos(TAU*i/sides) + v*sin(TAU*i/sides)) for i in range(sides)]))
        for first, second in zip(rings, rings[1:]):
            self.bridge(first, second, smooth)
        if closed:
            self.bridge(rings[-1], rings[0], smooth)
        else:
            self.face(rings[0][::-1]); self.face(rings[-1])

    def bar(self, a, b, radius, sides=12):
        axis = b-a
        self.profile(a, axis, [(0, radius), (axis.length, radius)], sides)

    def eye(self, origin, axis, length, outer, bore, sides=20):
        self.profile(origin, axis, [(-length/2, bore), (-length/2, outer*.92), (-length*.39, outer),
                                    (length*.39, outer), (length/2, outer*.92), (length/2, bore)], sides, True)

    def finish(self, name, parent, frame, material, weld=False):
        mesh = bpy.data.meshes.new(name)
        inv = frame.inverted()
        mesh.from_pydata([inv @ p for p in self.vertices], [], self.faces)
        for poly, smooth in zip(mesh.polygons, self.smooth):
            poly.use_smooth = smooth
        bm = bmesh.new()
        bm.from_mesh(mesh)
        if weld:
            bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=0.000001)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
        bm.to_mesh(mesh); bm.free()
        mesh.update()
        uv = mesh.uv_layers.new(name='UVMap')
        # Box projection retains millimetre scale on every component, including trim.
        for face in mesh.polygons:
            n = face.normal
            k = max(range(3), key=lambda j: abs(n[j]))
            u, v = (k + 1) % 3, (k + 2) % 3
            for li in face.loop_indices:
                p = mesh.vertices[mesh.loops[li].vertex_index].co
                uv.data[li].uv = (.5 + .35*p[u], .5 + .35*p[v])
        obj = bpy.data.objects.new(name, mesh)
        bpy.context.scene.collection.objects.link(obj)
        obj.parent = parent
        mesh.materials.append(material)
        return obj


def make_wheel(w, centre, radius, halfwidth, parent, finish):
    sign = 1 if centre.x > 0 else -1
    out = X * sign
    def pos(x, r, a):
        return centre + out*x + r*(Y*cos(a) + Z*sin(a))

    # Parameterise the crown by distance around its meridian so shoulder blocks
    # keep their section as they wrap from the tread onto the sidewall.
    profile = [
        (0, 0, .020), (.44, .44, .020), (.63, .63, .024),
        (.82, .77, .033), (1.02, .85, .048), (1.18, .90, .061),
        (1.36, .94, .079), (1.50, .95, .090),
    ]
    casing = [(x*halfwidth, radius-drop) for _, x, drop in profile]
    casing += [(halfwidth, (.184+radius-.09)/2), (.984*halfwidth,.195),
               (.92*halfwidth,.186), (.76*halfwidth,.176)]
    tyre = Parts()
    tyre.profile(centre, out, [(-x,r) for x,r in casing[:0:-1]] + casing, 80, True)

    def sidewall_x(r):
        for (a,ra),(b,rb) in zip(casing,casing[1:]):
            if rb <= r <= ra and ra > rb:
                return a+(b-a)*(ra-r)/(ra-rb)
        raise ValueError('Sidewall bead outside section')

    # Raised ribs have a tapered cross section and sit on the actual sidewall.
    # Leave the middle of the sidewall open, as on an unlettered competition tyre.
    for side in (-1,1):
        bead_positions = [(.190,.0014), (.195,.0007), (.202,.0008),
                          (radius-.075,.0008), (radius-.070,.0013)]
        if side < 0:
            bead_positions = bead_positions[::3]
        for rr, width in bead_positions:
            x = sidewall_x(rr)
            stations = [(side*(x-.001),rr-width),
                        (side*min(halfwidth,x+.0009),rr-width*.35),
                        (side*min(halfwidth,x+.0012),rr+width*.35),
                        (side*(x-.001),rr+width)]
            tyre.profile(centre,out,stations,56,True)
    finish(tyre,'TyreCarcass',parent,'tyre')

    def rubber_point(u, theta, lift):
        distance = abs(u)
        for (t0,x0,drop0),(t1,x1,drop1) in zip(profile,profile[1:]):
            if distance <= t1:
                t = (distance-t0)/(t1-t0)
                dx = (x1-x0)*halfwidth
                dr = drop1-drop0
                length = (dx*dx+dr*dr)**.5
                x = halfwidth*(x0+(x1-x0)*t) + lift*dr/length
                r = radius - drop0-(drop1-drop0)*t + lift*dx/length
                return pos((-1 if u < 0 else 1)*min(x,halfwidth), r, theta)
        raise ValueError('Tread block outside crown')

    tread = Parts()
    count = 32 if w.endswith('F') else 36
    pitch = TAU/count

    def lug(uc, half_span, angle, length, lift, skew):
        rings = []
        sections = [(-1,.80,.83),(-.80,1,1),(.80,1,1),(1,.80,.83)]
        if abs(uc) > .45:
            sections.insert(2,(0,1,1))
        for t, corner, cap in sections:
            u = uc + t*half_span
            a = angle + skew*pitch*t
            h = length * corner * pitch
            # Nearly upright block walls and two bevels catch distinct highlights.
            rings.append(tread.ring([
                rubber_point(u,a-h,-.002),
                rubber_point(u,a+h,-.002),
                rubber_point(u,a+h*.94,(lift-.0028)*cap),
                rubber_point(u,a+h*.78,lift*cap),
                rubber_point(u,a-h*.78,lift*cap),
                rubber_point(u,a-h*.94,(lift-.0028)*cap),
            ]))
        # The shoulder-lug end conforms to the sidewall and is not planar.
        # Keep its tessellation explicit, so each triangle gets its own UV plane.
        for ring in (rings[0][::-1], rings[-1]):
            points = [tread.vertices[i] for i in ring]
            for triangle in tessellate_polygon([points]):
                tread.face([ring[i] for i in triangle])
        for first,second in zip(rings,rings[1:]):
            tread.bridge(first,second)

    # Offset the central pair by half a pitch. A three-row sequence alternates
    # long and short shoulder lugs, exposing rubber channels between square tops.
    for row in range(count):
        for side in (-1,1):
            index = (row+(side>0)) % 3
            angle = pitch*(row+(.51 if side>0 else 0))
            lug(side*(.255 + (.025,-.026,.0)[index]), (.202,.187,.195)[index],
                angle, (.327,.287,.300)[index], .020, side*(.028,-.020,.025)[index])
            outside = (1.32,1.035,1.14)[index]
            inside = (.51,.47,.54)[index]
            lug(side*(outside+inside)/2, (outside-inside)/2,
                angle+(.48,.52,.44)[index]*pitch, (.270,.33,.294)[index],
                (.017,.019,.018)[index], side*(.047,.016,-.031)[index])
            if index == 1:
                # A separate buttress protects the shoulder below the short lug.
                lug(side*1.285,.173,angle+.59*pitch,.205,.010,side*.026)
    finish(tread,'TreadBlocks',parent,'tyre')

    steel = Parts()
    dish = [(.032,.54),(.052,.54),(.072,.49),(.09,.35),(.115,.30),(.14,.36),(.152,.45),(.160,.62)]
    def depth(r):
        for (a,x), (b,y) in zip(dish,dish[1:]):
            if r <= b:
                return halfwidth*(x+(r-a)/(b-a)*(y-x))
        return halfwidth*dish[-1][1]
    # Eight pierced windows, each made from a pierced and returned sector of the stamping.
    # The wall is a continuous mesh, with front and rear faces connected around each hole.
    n = 8
    arcsteps = 8
    r0, r1, rc = .075, .149, .114
    for j in range(n):
        a = TAU*(j+.5)/n
        a0, a1 = a-pi/n, a+pi/n
        rim = [(r0, a0+(a1-a0)*k/arcsteps) for k in range(arcsteps)]
        rim += [(r0+(r1-r0)*k/4, a1) for k in range(4)]
        rim += [(r1, a1-(a1-a0)*k/arcsteps) for k in range(arcsteps)]
        rim += [(r1-(r1-r0)*k/4, a0) for k in range(4)]
        raw = []
        for r, alpha in rim:
            dr, dt = r*cos(alpha-a)-rc, r*sin(alpha-a)
            raw.append(atan2(dt,dr))
        loops = []
        for back, shrink in [(False,0),(False,.022),(False,.0195),(True,.0195),(True,0)]:
            verts = []
            for (r, alpha), phi in zip(rim, raw):
                if shrink:
                    radial = rc+shrink*cos(phi)
                    tang = shrink*1.1*sin(phi)
                    r, alpha = (radial**2+tang**2)**.5, a+atan2(tang,radial)
                x = depth(r) - (.0038 if back else .001 if shrink==.0195 else 0)
                verts.append(pos(x,r,alpha))
            loops.append(steel.ring(verts))
        for first,second in zip(loops,loops[1:]): steel.bridge(first,second,True)
    for radii in [(.032,.052,.067,r0), (r1,.153,.160)]:
        rings = [(depth(r),r) for r in radii]
        inner = [(x-.0038,r) for x,r in reversed(rings)]
        # Append front and rear annuli independently; holes connect them across the sectors.
        for rows in [rings, inner]:
            prior=None
            for x,r in rows:
                loop=steel.ring([pos(x,r,TAU*i/(n*arcsteps)) for i in range(n*arcsteps)])
                if prior is not None: steel.bridge(prior,loop,True)
                prior=loop
    for radius in (.032, .160):
        front = steel.ring([pos(depth(radius), radius, TAU*i/(n*arcsteps)) for i in range(n*arcsteps)])
        back = steel.ring([pos(depth(radius)-.0038, radius, TAU*i/(n*arcsteps)) for i in range(n*arcsteps)])
        steel.bridge(front, back, True)
    # Rolled bead flange and drop-centre barrel (outer lip diameter 372 mm).
    steel.profile(centre,out,[(.62*halfwidth,.159),(.75*halfwidth,.167),(.82*halfwidth,.173),
        (.87*halfwidth,.1815),(.85*halfwidth,.1858),(.81*halfwidth,.186),(.77*halfwidth,.181),
        (-.69*halfwidth,.181),(-.77*halfwidth,.184),(-.81*halfwidth,.183),(-.82*halfwidth,.176),
        (-.68*halfwidth,.170),(-.46*halfwidth,.161),(.59*halfwidth,.157)],64,True)
    finish(steel,'SteelRim',parent,'rim',weld=True)
    fasteners = Parts(); hubs = Parts()
    hubs.profile(centre,out,[(.38*halfwidth,.030),(.54*halfwidth,.033),(.63*halfwidth,.028),(.64*halfwidth,.025)],32)
    for i in range(5):
        base = pos(depth(.054)+.0007,.054,TAU*i/5)
        fasteners.profile(base,out,[(0,.012),(.002,.012),(.0028,.010)],16)
        fasteners.profile(base,out,[(.0028,.0087),(.010,.0094),(.012,.0076)],6,smooth=False)
    valve = pos(halfwidth*.69,.156,pi*.78)
    hubs.bar(valve,valve+out*.010,.0033,8)
    finish(fasteners,'WheelLugNuts',parent,'metal'); finish(hubs,'WheelHardware',parent,'trim_black')


def make_suspension(w, p, centre, up, lower, damper, rod, spring, shaft, steering, susp, root, finish, spring_spec):
    sign = 1 if centre.x > 0 else -1
    axle = sign * X
    fixed = Parts(); fixedmetal = Parts(); tower = Parts()
    for level,dummy,radius in [('UP',up,.014),('LO',lower,.019)]:
        arm=Parts(); arm_bolts=Parts()
        outer = p['ARM_'+level+'_OUT']
        for end in ['F','R']:
            inner = p['ARM_'+level+'_IN_'+end]
            arm.bar(inner,outer,radius)
            # Elastomer mounting sleeve on a fixed fork and through-bolt.
            arm.eye(inner,Y,.052,radius*1.53,.009,16)
            for side in [-1,1]:
                point = inner + Y * side*.032
                fixed.eye(point,Y,.006,radius*1.65,.009,16)
                fixed.bar(point,point-axle*.047-Z*.003,radius*.82)
            fixedmetal.bar(inner-Y*.039,inner+Y*.039,.0085,12)
            fixedmetal.profile(inner+Y*.036,Y,[(0,.013),(.006,.013)],6,smooth=False)
            fixedmetal.profile(inner-Y*.036,-Y,[(0,.012),(.008,.012)],6,smooth=False)
        # Ball joint cap and conical shank connect to cast upright.
        arm.profile(outer,Z,[(-.017,.014),(-.011,.024),(.006,.026),(.015,.020),(.020,.011)],16)
        arm_bolts.profile(outer,Z,[(.018,.010),(.027,.010)],6,smooth=False)
        finish(arm,'Wishbone'+level,dummy,'frame_black'); finish(arm_bolts,'BallPin'+level,dummy,'metal')
    for end in ['F','R']:
        a,b = p['ARM_LO_IN_'+end],p['ARM_UP_IN_'+end]
        fixed.bar(a-axle*.047,b-axle*.047,.019)
    top,bot=p['DAMPER_TOP'],p['DAMPER_BOT']
    axis=(bot-top).normalized(); length=(bot-top).length
    for end in ['F','R']:
        point=p['ARM_UP_IN_'+end]-axle*.043
        tower.bar(point,top,.017 if end=='R' else .019)
    tower.bar(p['ARM_UP_IN_F']-axle*.043,p['ARM_UP_IN_R']-axle*.043,.018)
    # Two fixed cheeks straddle the rubber upper eye.
    upper_fork=Parts()
    for s in [-1,1]:
        a=top+X*.021*s
        upper_fork.eye(a,X,.006,.021,.009,16)
    finish(upper_fork,'UpperMountClevis',root,'metal')
    finish(fixed,'PivotClevis',root,'frame_black'); finish(fixedmetal,'PivotFasteners',root,'metal')
    finish(tower,'ShockTower',root,'frame_black')
    # Lower tab only fills the short gap from the asymmetric leading arm to the eye.
    armstart=p['ARM_LO_IN_F']; armaxis=(p['ARM_LO_OUT']-armstart).normalized()
    foot=armstart+armaxis*(bot-armstart).dot(armaxis)
    tab=Parts()
    for s in [-1,1]:
        point=bot+X*(s*.020)
        tab.eye(point,X,.005,.019,.008,16)
        tab.bar(point,foot+X*(s*.015),.008,10)
    finish(tab,'ShockTab',lower,'metal')

    shell=Parts(); piston=Parts(); cap=Parts(); lowers=Parts(); eyes=Parts(); pins=Parts()
    # The 22.5 mm barrel surrounds an 11 mm piston and stays clear of both eyes.
    shell.profile(top,axis,[(.014,.014),(.030,.0225),(.187,.0225),(.190,.024),
                            (.195,.024),(.198,.019),(.198,.012),(.037,.012)],32,closed=True)
    piston.profile(bot,-axis,[(.011,.011),(.241,.011),(.243,.010)],24)
    cap.profile(top,axis,[(.024,.025),(.032,.037),(.038,.039),(.050,.039),
                          (.054,.036),(.058,.036),(.063,.047),(.066,.0485),
                          (UPPER_SEAT_OFFSET,.0485),(UPPER_SEAT_OFFSET,.0222),
                          (.024,.017)],40,closed=True)
    lowers.profile(bot,-axis,[(.010,.014),(.015,.021),(.023,.027),(.026,.044),
                              (.029,.0485),(LOWER_SEAT_OFFSET,.0485),
                              (LOWER_SEAT_OFFSET,.0108),(.010,.0108)],40,closed=True)
    for origin, body, bolt, parent, title in [(top,eyes,pins,damper,'Upper'),(bot,Parts(),Parts(),rod,'Lower')]:
        body.eye(origin,X,.034,.018,.008,20)
        bolt.profile(origin,X,[(-.026,.008),(.024,.008),(.025,.011),(.030,.011)],6,smooth=False)
        finish(body,title+'ShockEye',parent,'trim_black'); finish(bolt,title+'ShockPin',parent,'metal')
    finish(shell,'DamperCylinder',damper,'metal'); finish(piston,'PistonRod',rod,'chrome')
    finish(cap,'AdjusterAndUpperSeat',damper,'damper_yellow'); finish(lowers,'LowerSpringSeat',rod,'metal')
    wire = Parts()
    ref=(X-axis*X.dot(axis)).normalized(); ort=axis.cross(ref).normalized()
    wire_r=spring_spec['wire']*.5; coil_r=spring_spec['coil_r'] - 6e-7  # Allow for Blender's float32 rotation round trip.
    span=length-UPPER_SEAT_OFFSET-LOWER_SEAT_OFFSET
    turns=9; steps=turns*24
    rings=[]
    for i in range(steps+1):
        t=i/steps; angle=TAU*turns*t
        radial=ref*cos(angle)+ort*sin(angle); tangential=ort*cos(angle)-ref*sin(angle)
        # Close-coiled ends, with the working turns at uniform pitch.
        run=turns*t
        pitch=(span-2*wire_r)/(turns-1)
        if run<1:
            rise=.5*pitch*run**2
            slope=pitch*run
        elif run>turns-1:
            rise=span-2*wire_r-.5*pitch*(turns-run)**2
            slope=pitch*(turns-run)
        else:
            rise=pitch*(run-.5)
            slope=pitch
        tangent=(tangential*(TAU*coil_r)+axis*slope).normalized()
        across=tangent.cross(radial).normalized()
        c=top+axis*(UPPER_SEAT_OFFSET+wire_r+rise)+radial*coil_r
        rings.append(wire.ring([c+wire_r*(radial*cos(TAU*j/8)+across*sin(TAU*j/8)) for j in range(8)]))
    for a,b in zip(rings,rings[1:]): wire.bridge(a,b,True)
    wire.face(rings[0][::-1]); wire.face(rings[-1]); finish(wire,'CoilWire',spring,'chrome')

    sa,sb=p['SHAFT_IN'],p['SHAFT_OUT']; drive=Parts(); boots=Parts(); bands=Parts()
    drive.bar(sa,sb,.0135,16)
    for point,d in [(sa,axle),(sb,-axle)]:
        profile=[(0,.029),(.008,.039),(.016,.038)]
        for i in range(5):
            start=.016+i*.012; rr=.043-i*.0045
            profile += [(start+.002,rr),(start+.005,rr),(start+.010,rr-.009)]
        profile += [(.080,.020),(.086,.017)]
        boots.profile(point,d,profile,20)
        for off,rr in [(.008,.0393),(.079,.0207)]:
            bands.profile(point,d,[(off,rr),(off+.003,rr)],20)
    finish(drive,'Driveshaft',shaft,'metal'); finish(boots,'CVBellows',shaft,'trim_black'); finish(bands,'CVClips',shaft,'chrome')
    tie=Parts(); ends=Parts()
    t0,t1=p['TIEROD_OUT'],p['TIEROD_IN']; inward=(t1-t0).normalized(); span=(t1-t0).length
    tie.profile(t0,inward,[(.009,.008),(.052,.008),(.061,.011),(.066,.011),(span-.045,.011),(span-.04,.0075),(span+.034,.0075)],14)
    for t in [t0,t1]:
        ends.eye(t,Z,.019,.017,.006,16)
        ends.profile(t,Z,[(-.013,.006),(.015,.006),(.015,.009),(.020,.009)],6,smooth=False)
    finish(tie,'ToeRod',steering,'metal'); finish(ends,'LinkBearings',steering,'frame_black')
    upright=Parts(); bearing=Parts(); rotor=Parts(); caliper=Parts()
    hub=p['SHAFT_OUT']+.031*axle
    for k in ['ARM_UP_OUT','ARM_LO_OUT','TIEROD_OUT']:
        ball=p[k]
        upright.bar(ball,hub,.019 if k=='TIEROD_OUT' else .025,12)
        upright.eye(ball,Z,.022,.021,.008,16)
    bearing.profile(hub,axle,[(-.045,.032),(-.021,.047),(.037,.047),(.045,.038)],24)
    disc=centre-axle*.031
    rotor.eye(disc,axle,.009,.123,.045,48)
    for i in range(5):
        a=TAU*i/5
        bearing.bar(disc-axle*.009+(Y*cos(a)+Z*sin(a))*.042,disc+axle*.008+(Y*cos(a)+Z*sin(a))*.042,.006,8)
    caliper.profile(disc-Y*.103, Z,[(-.044,.018),(-.037,.024),(.039,.024),(.045,.018)],10)
    finish(upright,'Upright',susp,'frame_black'); finish(bearing,'HubBearing',susp,'metal'); finish(rotor,'BrakeDisc',susp,'metal'); finish(caliper,'BrakeCaliper',susp,'trim_black')


def build(root, mats, hp):
    frames={root:root.matrix_world.copy()}
    def dummy(name,point,parent,rotation=None):
        frame=Matrix.Translation(point)
        if rotation is not None: frame=frame@rotation.to_matrix().to_4x4()
        obj=bpy.data.objects.new(name,None); bpy.context.scene.collection.objects.link(obj)
        obj.parent=parent; obj.matrix_basis=frames[parent].inverted()@frame
        obj.empty_display_type='PLAIN_AXES'; obj.empty_display_size=.035
        frames[obj]=frame
        return obj
    for wheel,data in hp['wheels'].items():
        p={k:Vector(v) for k,v in data['points'].items()}; centre=Vector(data['wheel_centre'])
        wh=dummy('WHEEL_'+wheel,centre,root); susp=dummy('SUSP_'+wheel,centre,root)
        def link(name,point,target,parent,dir_parent):
            result=dummy(name+'_'+wheel,point,parent,(target-point).to_track_quat('-X','Z'))
            dummy('DIR_'+name+'_'+wheel,target,dir_parent)
            return result
        def finish(part,name,parent,mat,weld=False):
            return part.finish(name+'_'+wheel,parent,frames[parent],mats[mat],weld)
        def arm(level):
            base='ARM_'+level
            return link(base,(p[base+'_IN_F']+p[base+'_IN_R'])/2,p[base+'_OUT'],root,susp)
        up=arm('UP'); lower=arm('LO')
        sa=link('SHAFT',p['SHAFT_IN'],p['SHAFT_OUT'],root,susp)
        front=wheel.endswith('F')
        steering=link('TIEROD' if front else 'TOELINK',p['TIEROD_OUT'],p['TIEROD_IN'],susp,root)
        top,bot=p['DAMPER_TOP'],p['DAMPER_BOT']
        damper=link('DAMPER_TOP',top,bot,root,lower); rod=link('DAMPER_ROD',bot,top,lower,root)
        spring=dummy('SPRING_'+wheel,top+(bot-top).normalized()*UPPER_SEAT_OFFSET,damper,(bot-top).to_track_quat('Z','Y'))
        make_wheel(wheel,centre,hp['tyre_radius']['f' if front else 'r'],.0999998 if front else .135,wh,finish)
        make_suspension(wheel,p,centre,up,lower,damper,rod,spring,sa,steering,susp,root,finish,hp['spring'])
    bpy.context.view_layer.update()
