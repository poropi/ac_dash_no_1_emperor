"""Cut and sewn racing overalls, balaclava and lace-up boots. Metres, +Y forward."""
from math import cos, pi, sin, sqrt, tau

import bpy
import numpy as np

from driver_geometry import Part, V, rig


IVORY = (235, 229, 215)
RED, ORANGE, YELLOW = (222, 57, 60), (241, 141, 4), (252, 179, 46)
# Heights in garment UV space, angular slope, drift, depth in metres.
FOLDS = {
    'torso': [
        (.075, .060, .009, .0037), (.135, -.073, .005, .0031),
        (.22, .065, .014, .0032), (.28, -.063, .011, .0026),
        (.41, .060, .013, .0018), (.51, -.067, .011, .0014)],
    'hips': [(.32, .12, .035, .0021), (.58, -.09, .016, .0019),
             (.87, .078, .026, .0017)]
}
# Each gather has its own circumferential reach and a tapered return. The
# valley of a flexed sleeve or trouser leg receives the broadest pleats.
# (height, angular centre, span, slope, bow, height width, relief in metres)
GATHERS = {
    'sleeve': [
        (.047,.66,.20, .085,-.024,.019,.0044), (.118,.19,.15,-.085,.030,.024,.0060),
        (.17,.83,.18, .113,.018,.016,.0042), (.202,.44,.17,-.097,.045,.031,.0053),
        (.318,.06,.22, .120,-.022,.019,.0064), (.364,.35,.20,-.133,.037,.031,.0090),
        (.263,.78,.14,-.164,.027,.021,.0062), (.322,.90,.12,.208,-.053,.015,.0049),
        (.393,.75,.16, .093,.038,.021,.0080), (.448,.20,.21, .133,-.064,.037,.0084),
        (.512,.60,.19,-.103,-.027,.025,.0057), (.636,.94,.15,.142,.035,.026,.0036),
        (.722,.41,.14,-.105,.015,.025,.0024)],
    'leg': [
        (.062,.27,.22,-.046,.019,.018,.0076), (.093,.65,.19,.075,-.024,.026,.0092),
        (.136,.05,.21,-.067,.032,.023,.0090), (.149,.47,.16,.083,-.021,.029,.0075),
        (.208,.84,.17,.080,-.036,.026,.0075), (.273,.14,.13,-.110,.012,.019,.0036),
        (.345,.66,.18,-.091,.029,.030,.0067), (.379,.19,.16,.098,-.037,.022,.0057),
        (.303,.95,.14,.146,-.019,.015,.0061), (.412,.93,.15,-.131,.022,.019,.0083),
        (.469,.12,.15,.134,.020,.016,.0067), (.409,.56,.21,.112,.038,.026,.0082), (.457,.80,.18,-.083,-.044,.031,.0077),
        (.503,.45,.20,-.114,.034,.030,.0051), (.573,.10,.14,.090,.023,.020,.0031),
        (.678,.69,.13,-.095,.035,.024,.0027), (.783,.19,.20,.086,-.026,.025,.0032),
        (.888,.56,.22,-.085,.019,.029,.0042), (.944,.84,.16,.067,.012,.025,.0038)]
}

CELLS = {'torso': (0, 0), 'sleeve': (1, 0), 'leg': (2, 0), 'hips': (3, 0),
         'binding': (0, 1), 'neck': (1, 1), 'boot': (2, 1), 'trim': (3, 1)}
SLEEVE_LANE = .0068
TROUSER_LANE = .0069


def tape_edges(radius, radians_per_uv, projected_lane, side_depth=None):
    """Develop a three-colour outside panel around the front and back faces.

    The front and rear orthographs see a point on the section displaced
    inward by r*(1-cos(a)). Space the edge bindings by that displacement:
    a fixed angular width gives a hairline near the silhouette and a broad
    stripe on the face. The two panels meet at the garment silhouette.
    """
    def angle(lanes):
        inset = np.minimum(lanes*projected_lane/radius, .95)
        return np.arccos(1-inset)/radians_per_uv

    if side_depth is None:
        one, two, three = (angle(i) for i in (1.15, 2., 3.))
        return (-three, -two, -one, 0., 0., one, two, three)

    # Narrow version: three widths on the outward-front panel are specified
    # directly in the side elevation. A narrow folded return is visible from
    # behind. A pale channel between them reads edge-on in the other views.
    back_start = np.arcsin(np.minimum(.0063/side_depth,.8))
    back_inset = radius*(1-np.cos(back_start))
    back_one, back_two, back_three = (angle((back_inset+i*.002)/projected_lane) for i in (1,2,3))
    start, end = .004, .0452
    front = [np.arcsin(np.minimum((start+(end-start)*i/3)/side_depth,.96))/radians_per_uv
             for i in range(4)]
    return (-back_three, -back_two, -back_one, -back_start/radians_per_uv, *front)


def sleeve_radius(v):
    return np.interp(v,[0,.15,.37,.66,.82,.91,1],
                       [.033,.041,.047,.053,.050,.040,.028]) * .954


def sleeve_depth(v):
    return np.interp(v,[0,.15,.37,.66,.82,.91,1],
                       [.037,.050,.058,.065,.064,.057,.030])


def cloth_relief(kind, u, v):
    """Off-grain folds thin out before crossing to the next garment panel."""
    relief = 0
    if kind in GATHERS:
        for height, peak, span, slope, bow, width, depth in GATHERS[kind]:
            # Window the pleat along the seam, so its two ends die into the fabric.
            delta = (u - peak + .5) % 1 - .5
            local = delta / span
            mask = np.exp(-1.18*local**2)
            crest = height + slope*np.sin(4.5*delta) + bow*(1-np.cos(8.3*delta))
            t = (v-crest) / width
            relief += depth*mask*(1.35*np.exp(-t*t)-.83*np.exp(-((t+.91)/.73)**2))
        return relief*np.clip(v/.048,0,1)**1.5 if kind=='leg' else relief
    for k, (height, slope, drift, depth) in enumerate(FOLDS[kind]):
        angle = tau * u + 1.73 * k
        centre = height + slope*np.sin(angle) + drift*np.sin(2*angle+.4)
        envelope = .22 + .78*(.5 + .5*np.cos(tau*u - k*2.02))**.7
        width = .024 if kind in ('torso', 'hips') else .014
        t = (v-centre)/width
        relief += 1.35*depth*envelope*(np.exp(-t*t)-.66*np.exp(-((t+.91)/.78)**2))
    return relief


def make_materials(side_width=False):
    """Bake weave, welt, stitching and coloured tape to a shared sRGB atlas."""
    side = 512
    j, i = np.mgrid[:side, :side]
    u, v = (i+.5)/side, (j+.5)/side
    rng = np.random.default_rng(4107)
    weave = (.62*np.sin((i+j)*pi*.51) + .49*np.sin((2*i-j)*pi*.52)
             + rng.normal(0, .78, u.shape))
    atlas = np.ones((side*2, side*4, 4), dtype=np.float32)
    for kind, (cx, cy) in CELLS.items():
        base = {'boot': (46, 45, 43), 'neck': (38, 37, 35),
                'binding': (226, 219, 204), 'trim': (45, 44, 41)}.get(kind, IVORY)
        tile = np.empty((*u.shape, 3), np.float64)
        tile[:] = base

        def relief(amount):
            tile[:] += np.asarray(amount)[..., None]

        def seam(dist, width=.003, strength=18, length=v):
            # Double-needle topstitch: soft welt, needle holes, raised dashes.
            relief(-strength*np.exp(-(dist/width)**2))
            relief(4*np.exp(-((dist-.004)/.003)**2))
            line = np.exp(-((abs(dist)-.006)/.0019)**2)
            dashes = (np.cos(tau*length*72) > -.16)
            relief(line*(5.3*dashes - 3.8*(~dashes)))

        def tape(distance, edges, mask=1):
            # UV increases toward the front. In the references the sleeve
            # reads red to yellow inward from either silhouette, while the
            # rear of the trousers and coat reads yellow to red.
            back = (YELLOW, ORANGE, RED) if kind=='sleeve' else (RED, ORANGE, YELLOW)
            inks = (*back, None, RED, ORANGE, YELLOW)
            for idx, color in enumerate(inks):
                if color is None:
                    continue
                lo, hi = edges[idx:idx+2]
                alpha = np.clip((distance-lo)*side+.5, 0, 1)
                alpha *= np.clip((hi-distance)*side+.5, 0, 1)*mask
                tile[:] = tile*(1-alpha[..., None]) + np.array(color)*alpha[..., None]
            seam(np.maximum(edges[0]-distance,distance-edges[-1]),width=.0019,strength=9*mask)

        if kind in FOLDS or kind in GATHERS:
            # Shallow light changes from the same asymmetric creases as the mesh.
            d = cloth_relief(kind, u, v)
            relief(1150*d + 62*(d-cloth_relief(kind, u, v+.004))/.004)
            relief(weave)
        if kind == 'torso':
            front = abs(u-.5)
            back = np.minimum(u, 1-u)
            across = np.minimum(abs(u-.25), abs(u-.75))
            signed = across*np.where(front < .25, 1, -1)
            # The vertical side tape terminates beneath the armscye.
            panel = np.clip((.80-v)/.13, 0, 1)
            radius = np.interp(v,[0,.35,.70,.85,1],[.12,.13,.17,.165,.07])
            tape(signed,tape_edges(radius,tau,.0060,.10 if side_width else None),panel)
            seam(front-.010, width=.0026, strength=30)
            seam(front-.019, width=.0019, strength=17)
            seam(back, width=.0025, strength=11)
            shaped = .10 + .078*v**1.6 - .014*np.sin(pi*v)
            seam(front-shaped, strength=21)
            seam(back-(.12+.058*v**1.4), strength=10)
            # Underarm crescent inset and the shoulder yoke seam.
            seam(abs(front-.23)-.055*np.sqrt(np.clip((v-.49)*2,0,1)),
                 strength=10*np.clip((v-.49)*10,0,1))
        elif kind == 'sleeve':
            edges = tape_edges(sleeve_radius(v),tau,SLEEVE_LANE,
                               sleeve_depth(v) if side_width else None)
            tape(u-.5,edges,np.clip((.94-v)/.10,0,1))
            seam(np.minimum(u, 1-u)-.080, strength=24)
            seam(v-.034, width=.0022, strength=16, length=u)
            seam(v-(.873+.035*np.cos(tau*u)), strength=13, length=u)
        elif kind == 'leg':
            radius = np.interp(v,[0,.10,.32,.50,.70,.86,1],
                               [.043,.051,.059,.061,.073,.082,.090])
            # At the crotch the circular trouser section opens into the
            # upper half-pelvis ellipse (16 of the leg's 24 UV intervals).
            hip_blend = np.clip((v-.86)/.14,0,1)
            radius = (1-hip_blend)*radius + hip_blend*.165
            radians = (1-hip_blend)*tau + hip_blend*pi*1.5
            depth = np.interp(v,[0,.2,.45,.65,.85,1],[.049,.066,.065,.082,.099,.11])
            tape(1/3-u,tape_edges(radius,radians,TROUSER_LANE,depth if side_width else None))
            front = abs(u-.095)
            seam(front-(.085+.015*v), strength=14)
            seam(abs(u-.595)-.09, strength=8)
            knee_zone = np.clip((.27-front)*8,0,1)
            for h in (.415,.517):
                seam(v-h-.022*np.cos(tau*(u-.09)), strength=17*knee_zone, length=u)
            seam(v-.052, width=.0019, strength=20, length=u)
            relief(-4*np.exp(-((v-.026)/.024)**2))
        elif kind == 'hips':
            # The final leg ring uses 16 of its 24 edges for the hip panel.
            # Scaling by 24/16 at the join preserves colour and tape width.
            radius = np.interp(v,[0,.45,.86,1.],[.165,.157,.138,.13])
            depth = np.interp(v,[0,.45,.86,1.],[.11,.114,.098,.091])
            tape(.5-u,tape_edges(radius,pi,TROUSER_LANE,depth if side_width else None))
            seam(np.minimum(u, 1-u)-.006, strength=16)
            seam(abs(u-.18)-.083, strength=9)
            pocket = .33+.16*(v-.45)
            seam(u-pocket, strength=13*np.clip((v-.17)*6,0,1), width=.0035)
            seam(u-.046*(1-np.exp(-v*9)), width=.0028,
                 strength=12*np.clip(1-(v-.87)*12,0,1))
        elif kind == 'binding':
            relief(weave)
            seam(v-.11, width=.018, strength=13, length=u)
            seam(v-.89, width=.018, strength=13, length=u)
        elif kind == 'neck':
            relief(weave + 1.9*np.sin(v*47 + 2.9*np.cos(tau*u)))
            relief(-3.2*np.maximum(0,np.cos(tau*(v*7+.1*np.sin(tau*u))))**3)
        elif kind == 'boot':
            relief(weave*.85 + 6*np.cos(tau*(u-.5))**2)
            front = abs(u-.5)
            # Low polished toe cap, matte tongue, padded heel counter.
            toe_edge = .34 - .24*np.minimum(front/.40,1.)**1.8
            tongue = np.clip((.095-front)*63,0,1)*np.clip((v-.30)*20,0,1)
            counter = np.clip((front-.32)*16,0,1)*np.clip((.72-v)*9,0,1)
            relief(6*np.clip((toe_edge-v)*20,0,1) - 9*tongue - 8*counter)
            seam(v-toe_edge,width=.008,strength=21,length=u)
            seam(v-toe_edge-.020,width=.005,strength=10,length=u)
            seam(front-(.070+.065*(1-v)), width=.006, strength=21)
            seam(front-(.088+.065*(1-v)), width=.003, strength=7)
            seam(v-(.45+.21*np.cos(tau*u)), strength=11, length=u)
            quarter = .28+.36*(front/.5)**1.7
            side_mask = np.clip((front-.095)*15,0,1)
            seam(v-quarter,width=.006,strength=17*side_mask,length=u)
            relief(15*side_mask*np.exp(-((v-quarter+.016)/.0065)**2))
            seam(v-.905, strength=12, length=u)
            seam(np.minimum(u,1-u)-.052, strength=9)
            for n in range(4):
                seam(v-.25-n*.059-.036*np.cos(tau*u), strength=4, length=u)
        elif kind == 'trim':
            # Sole rubber, shoelace, brushed metal, ivory belt loops.
            for low, high, colour in [(0,.25,(33,32,30)),(.25,.5,(74,72,65)),
                                      (.5,.75,(144,142,131)),(.75,1,(226,219,204))]:
                tile[(u>=low)&(u<high)] = colour
            relief(weave + 1.6*np.sin(i*.6 + j*2.1))
        atlas[cy*side:(cy+1)*side,cx*side:(cx+1)*side,:3] = np.clip(np.rint(tile),0,255)/255
    pic = bpy.data.images.new('driver_tailoring.png', side*4, side*2, alpha=True)
    pic.colorspace_settings.name = 'sRGB'
    pic.pixels.foreach_set(atlas.ravel())
    pic.pack()
    result = {}
    for key, rough, colour in [('suit',.78,IVORY),('neck',.87,(38,37,35)),
                               ('boots',.37,(46,45,43)),('buckle',.34,(144,142,131))]:
        mat = bpy.data.materials.new('driver_'+key)
        mat.use_nodes = True
        mat.diffuse_color = tuple((c/255)**2.2 for c in colour)+(1,)
        bsdf = mat.node_tree.nodes.get('Principled BSDF')
        bsdf.inputs['Roughness'].default_value = rough
        if key == 'buckle':
            bsdf.inputs['Metallic'].default_value = .55
        image = mat.node_tree.nodes.new('ShaderNodeTexImage')
        image.image = pic
        mat.node_tree.links.new(image.outputs['Color'], bsdf.inputs['Base Color'])
        result[key] = mat
    return result


def atlas_uv(kind, heights=None, swatch=None):
    col, row = CELLS[kind]
    def map_uv(i, j, u, v):
        if heights is not None:
            v = heights[i]
        if swatch is not None:
            u = (swatch+.08+.84*u)/4
        # Leave room for bilinear filtering inside each panel.
        return ((col+.003+.994*u)/4, (row+.003+.994*v)/2)
    return map_uv


def ease(x):
    x = min(1., max(0., x))
    return x*x*(3-2*x)


def blend(a, b, f):
    return {a: 1-f, b: f} if 0<f<1 else {a if f<=0 else b: 1.}


def torso_weight(z):
    return blend(rig('Hips'), rig('Cest'), ease((z-.944)/.225))


def bias_v(v, u, sign):
    # The creases sit at slightly different heights on the two cuffs and knees.
    return v + .025*sign*sin(pi*v)**1.1*sin(tau*u+6.1*v)


def cloth_uv(kind, heights, sign):
    base=atlas_uv(kind)
    return lambda i,j,u,v: base(i,j,u,bias_v(heights[i],u,sign))


def arm_weight(z, side):
    arm, fore, clave = (rig(k+'_'+side) for k in ('Arm','ForeArm','Clave'))
    if z > 1.30:
        return blend(arm, clave, .44*ease((z-1.30)/.078))
    return blend(fore, arm, ease((z-1.045)/.084))


def leg_weight(z, side):
    leg, shin, foot = (rig(k+'_'+side) for k in ('Leg','Shin','Hill'))
    if z < .175:
        return blend(foot, shin, ease((z-.084)/.065))
    if z < .60:
        return blend(shin, leg, ease((z-.39)/.095))
    return blend(leg, rig('Hips'), ease((z-.758)/.16))


def sample(knots, at):
    return np.array([np.interp(at,[k[0] for k in knots],[k[col] for k in knots])
                     for col in range(1,len(knots[0]))])


def ellipse(z, rx, front, rear, n, kind=None, v=0):
    row = []
    for j in range(n):
        u = j/n
        a = tau*u
        depth = float(cloth_relief(kind,u,v)) if kind else 0
        row.append(((rx+depth)*sin(a), -(rear if cos(a)>0 else front)*cos(a)-depth*cos(a),z))
    return row


def coat(part, mats):
    shape = [(1.017,.119,.086,.084),(1.051,.127,.098,.087),(1.070,.131,.105,.094),
             (1.101,.125,.103,.089),(1.15,.132,.108,.094),(1.21,.144,.115,.102),
             (1.262,.162,.115,.11),(1.305,.173,.108,.104),(1.341,.174,.091,.093),
             (1.361,.156,.078,.083),(1.38,.115,.068,.073),(1.399,.065,.061,.060)]
    zlist = sorted(set([k[0] for k in shape]+[1.040,1.061,1.079,1.09,1.12,1.138,1.175,1.192,1.23,1.279,1.326]))
    vs = [(z-shape[0][0])/(shape[-1][0]-shape[0][0]) for z in zlist]
    rows = [ellipse(z,*sample(shape,z),26,'torso',v) for z,v in zip(zlist,vs)]

    def weights(i,j,p):
        z = p[2]
        if z > 1.275 and abs(p[0])>.092:
            side = 'L' if p[0]<0 else 'R'
            shoulder = ease((abs(p[0])-.092)/.085)*ease((z-1.275)/.073)
            return {rig('Cest'):1-.78*shoulder,rig('Clave_'+side):.52*shoulder,
                    rig('Arm_'+side):.26*shoulder}
        return torso_weight(z)
    part.grid(rows,mats['suit'],weights,uv=atlas_uv('torso',vs))

    # A double-fold stand collar with an offset throat closure.
    collar = [(1.379,.079,.072,.067),(1.386,.081,.073,.069),
              (1.391,.080,.073,.069),(1.407,.070,.066,.063),(1.414,.068,.064,.061)]
    part.grid([ellipse(*s,24) for s in collar],mats['suit'],rig('Cest'),uv=atlas_uv('binding'))
    throat = [ellipse(z,rx,front,back,24) for z,rx,front,back in
              [(1.38,.052,.053,.05),(1.407,.058,.058,.057),(1.422,.059,.059,.058),
               (1.437,.061,.061,.060),(1.455,.059,.059,.058),(1.473,.055,.054,.054)]]
    part.grid(throat,mats['neck'],lambda i,j,p:blend(rig('Cest'),rig('Nek'),ease((p[2]-1.385)/.064)),
              uv=atlas_uv('neck'))


def sleeve(part, mats, side, sign):
    # Horizontal coverage follows the slope of the sleeve, including the deltoid.
    shape = [(.917,.316,.017,.032,.037),(.922,.314,.016,.035,.040),
             (.930,.311,.014,.037,.043),(.942,.306,.010,.040,.046),
             (.988,.294,.002,.042,.050),(1.035,.277,-.004,.045,.054),
             (1.087,.257,-.013,.047,.058),(1.15,.238,-.009,.053,.061),
             (1.22,.215,-.004,.054,.064),(1.285,.197,0,.053,.066),
             (1.318,.187,0,.050,.064),(1.340,.176,0,.045,.060),
             (1.355,.164,.002,.035,.052),(1.364,.150,.004,.025,.041),
             (1.372,.132,.007,.010,.025)]
    first,last=shape[0][0],shape[-1][0]
    zs = sorted(set([k[0] for k in shape]+[.930,.958,.971,1.005,1.020,1.051,1.066,
                                            1.078,1.095,1.102,1.115,1.121,1.137,1.162,1.175,1.196,1.249,1.265]))
    vs = [(z-first)/(last-first) for z in zs]
    rows = []
    for z,v in zip(zs,vs):
        x,y,r,h = sample(shape,z)
        row=[]
        for j in range(20):
            u=j/20
            a=tau*(u-.5)
            fold=float(cloth_relief('sleeve',u,bias_v(v,u,sign)))
            tilt=.30 if z<1.325 else .30*max(0,1-(z-1.325)/.045)
            row.append((sign*(x+cos(a)*(r+fold)*sqrt(1-tilt**2)),
                        y+sin(a)*(h+fold),z+tilt*cos(a)*(r+fold)))
        rows.append(row)
    part.grid(rows,mats['suit'],lambda i,j,p:arm_weight(p[2],side),uv=cloth_uv('sleeve',vs,sign))


def trousers(part, mats, side, sign):
    # Two leg tubes meet along the perineal seam. Their outer arcs continue
    # directly to the waist, without a separate ellipsoid over the crotch.
    shape = [(.137,.121,-.016,.041,.048),(.144,.121,-.016,.044,.051),
             (.165,.121,-.014,.044,.053),(.184,.121,-.014,.052,.061),
             (.212,.120,-.010,.050,.062),(.267,.119,-.015,.055,.066),
             (.324,.116,-.018,.058,.069),(.39,.111,-.004,.059,.066),
             (.438,.106,.012,.057,.064),(.488,.106,.009,.061,.069),
             (.546,.105,.006,.065,.077),(.614,.101,.005,.071,.083),
             (.703,.096,-.002,.077,.093),(.768,.091,-.001,.082,.101),
             (.802,.087,-.003,.085,.106),(.856,.083,-.002,.084,.110)]
    zlist = sorted(set([k[0] for k in shape]+[.173,.196,.226,.246,.29,.34,.376,
                                             .203,.236,.406,.422,.457,.472,.51,.565,.645,.734,.827]))
    rows = []
    vs = [(z-.137)/(.856-.137) for z in zlist]
    n = 24
    for z,v in zip(zlist,vs):
        x,y,rx,ry=sample(shape,z)
        row=[]
        t=ease((z-.758)/(.856-.758))
        for j in range(n):
            u=j/n
            a=tau*(1/3-u)
            fold=float(cloth_relief('leg',u,bias_v(v,u,sign)))
            px=x+(rx+fold)*cos(a)
            py=y+(ry+fold)*sin(a)
            if j<=16:
                phi=pi*j/16
                top=(.165*sin(phi),.11*cos(phi)-.005,.861-.016*sin(phi))
            else:
                along=(j-16)/8
                top=(0.,-.115+.22*along,.861-.073*sin(pi*along))
            row.append((sign*((1-t)*px+t*top[0]),(1-t)*py+t*top[1],(1-t)*z+t*top[2]))
        rows.append(row)
    part.grid(rows,mats['suit'],lambda i,j,p:leg_weight(p[2],side),uv=cloth_uv('leg',vs,sign),caps=False)
    # Join across the inner arc of each leg by coincident bilateral vertices.
    top_rows=[rows[-1][:17]]
    for v,rx,front,rear,z in [(.13,.166,.109,.121,.878),(.28,.163,.105,.127,.898),
            (.45,.157,.101,.127,.933),(.67,.147,.099,.116,.967),
            (.86,.138,.094,.102,1.002),(1,.13,.089,.093,1.031)]:
        row=[]
        for j in range(17):
            u=j/16
            a=pi*u
            d=float(cloth_relief('hips',u,v))*sin(a)
            row.append((sign*(rx+d)*sin(a),((front if u<.5 else rear)+d)*cos(a),z))
        top_rows.append(row)
    hips_v=[0,.13,.28,.45,.67,.86,1.]
    part.grid(top_rows,mats['suit'],lambda i,j,p:leg_weight(p[2],side),
              uv=atlas_uv('hips',hips_v),wrap=False,caps=False)


def piping(part, line, radius, material, weight, swatch, n=6):
    """Round cord follows a smooth polyline; all points carry the same UV swatch."""
    line=[V(p) for p in line]
    rows=[]
    for i,p in enumerate(line):
        tangent=(line[min(i+1,len(line)-1)]-line[max(0,i-1)]).normalized()
        normal=tangent.cross(V((0,1,0)))
        if normal.length<.1:
            normal=tangent.cross(V((1,0,0)))
        normal.normalize()
        cross=tangent.cross(normal).normalized()
        rows.append([p+radius*(normal*cos(tau*k/n)+cross*sin(tau*k/n)) for k in range(n)])
    part.grid(rows,material,weight,uv=atlas_uv('trim',swatch=swatch))


def shoulder_tapes(part, mats, side_width=False):
    """Lay a continuous narrow facing over the raglan seam and shoulder cap."""
    from mathutils.bvhtree import BVHTree
    from mathutils.geometry import barycentric_transform
    # Interpolate the supporting cloth weights at each stitch across the seam.
    triangles=[]
    cursor=0
    for face in part.faces:
        is_shell=part.uvs[cursor][1] < .5
        cursor+=len(face)
        points=[part.verts[k] for k in face]
        if is_shell and len(face)==4 and min(p[2] for p in points)>1.19:
            triangles.extend(((face[0],face[1],face[2]),(face[0],face[2],face[3])))
    surface=BVHTree.FromPolygons(part.verts,triangles,all_triangles=True)
    path=[(.070,1.401),(.084,1.395),(.103,1.387),(.121,1.381),(.143,1.373),
          (.160,1.367),(.176,1.362),(.190,1.355),(.204,1.346),(.215,1.333),
          (.225,1.318),(.232,1.302),(.238,1.282),(.243,1.265)]
    for sign in (-1,1):
        rows, weights=[],[]
        for i,(x,z) in enumerate(path):
            pre=path[max(0,i-1)]
            nxt=path[min(len(path)-1,i+1)]
            normal=V((sign*(pre[1]-nxt[1]),0,nxt[0]-pre[0])).normalized()
            t=i/(len(path)-1)
            width=.024+.008*ease(t)
            centre=.012+.003*ease(t)
            row,ws=[],[]
            for j in range(7):
                across=j/6
                y=centre+(2*across-1)*width
                start=V((sign*x,y,z))+normal*.08
                hit,_,face_id,_=surface.ray_cast(start,-normal,.22)
                if hit is None:
                    raise ValueError('Shoulder tape missed the underlying sleeve')
                tri=triangles[face_id]
                basis=barycentric_transform(hit,*[V(part.verts[k]) for k in tri],
                      V((1,0,0)),V((0,1,0)),V((0,0,1)))
                # The facing is padded at the shoulder crest, feathering into
                # the sleeve. Both folded edges sit against the painted cloth.
                crest=1-abs((across-.43)/(.43 if across<.43 else .57))**1.2
                pad=.0007+.0053*crest*ease(t/.12)*(1-ease((t-.58)/.42))
                row.append(hit+normal*pad)
                w={}
                for v,f in zip(tri,basis):
                    for name,value in part.weights[v].items():
                        w[name]=w.get(name,0)+max(0.,f)*value
                total=sum(w.values())
                ws.append({k:val/total for k,val in w.items() if val>0})
            rows.append(row)
            weights.append(ws)
        def tape_uv(i,j,u,v):
            # Feather into the actual angular coordinates of the sleeve at
            # the join. The upper end follows the facing from collar to cap.
            t=i/(len(path)-1)
            y=.012+.003*ease(t)+(2*u-1)*(.024+.008*ease(t))
            angle=np.arcsin(np.clip(y/.064,-1,1))
            # The top facing uses the three wide lateral lanes. At its
            # lower end the UVs describe the same cross section as the arm.
            edges=tape_edges(sleeve_radius(.70),tau,SLEEVE_LANE,
                             sleeve_depth(.70) if side_width else None)
            # Each third of the shoulder facing belongs to one frontal lane.
            facing=np.interp(u,[0,1/3,2/3,1],edges[-4:])
            fade=ease((t-.55)/.45)
            distance=(1-fade)*facing+fade*angle/tau
            return atlas_uv('sleeve')(i,j,.5+distance,.70)
        part.grid(rows,mats['suit'],lambda i,j,p:weights[i][j],uv=tape_uv,wrap=False,caps=False)


def waist(part, mats):
    belt=[(1.003,.138,.098,.103),(1.006,.139,.100,.105),
          (1.010,.138,.100,.104),(1.041,.135,.099,.101),
          (1.045,.134,.097,.100)]
    part.grid([ellipse(*k,32) for k in belt],mats['suit'],lambda i,j,p:torso_weight(p[2]),
              uv=atlas_uv('binding'))
    for a in (.78*pi,1.22*pi,.35*pi,1.65*pi):
        rows=[]
        for z,extrude in [(1.000,0),(1.008,.003),(1.040,.003),(1.048,0)]:
            rx=.139+extrude
            ry=(.100 if cos(a)<0 else .104)+extrude
            rows.append([(rx*sin(a+t),-ry*cos(a+t),z) for t in (-.038,0,.038)])
        part.grid(rows,mats['suit'],lambda i,j,p:torso_weight(p[2]),uv=atlas_uv('binding'),
                  wrap=False,caps=False)
    outline=[]
    for cx,cz,start in [(.020,1.037,0),(-.020,1.037,90),(-.020,1.012,180),(.020,1.012,270)]:
        for a in np.linspace(start*pi/180,(start+90)*pi/180,4):
            x=cx+.0048*cos(a)
            outline.append((x,.102-.12*x*x,cz+.0048*sin(a)))
    piping(part,outline+[outline[0]],.0025,mats['buckle'],lambda i,j,p:torso_weight(p[2]),2,n=4)


def shoe(part, mats, side, sign):
    heel=rig('Hill_'+side)
    foot=rig('Foot_'+side)
    def weighting(i,j,p):
        if p[2]>.1:
            return leg_weight(p[2],side)
        return blend(heel,foot,.86*ease((p[1]-.035)/.089))
    # Boot section extents give an elongated toe box, a low instep, and a
    # close fitting ankle. The lower three rings form a separate rubber welt.
    rings=[(.000,.172,-.080,.044),(.003,.176,-.082,.047),
           (.012,.177,-.082,.048),(.017,.175,-.081,.047),
           (.021,.175,-.080,.046),(.029,.176,-.078,.047),
           (.039,.173,-.077,.045),(.048,.161,-.076,.044),
           (.057,.138,-.074,.043),(.069,.104,-.072,.042),(.078,.083,-.071,.040),
           (.097,.058,-.069,.039),(.12,.044,-.069,.035),
           (.143,.029,-.061,.034),(.163,.025,-.060,.033)]
    def row(z,front,rear,width):
        r=[]
        for j in range(20):
            a=tau*j/20
            # Slightly broader at the ball, narrower at the heel.
            toward=-cos(a)
            t=(toward+1)/2
            factor=.80+.28*t+.09*sin(pi*t)
            # Rounded-square toe and heel sections form stable sole edges.
            lateral=np.sign(sin(a))*abs(sin(a))**.91
            y=.5*(front+rear)+.5*(front-rear)*np.sign(toward)*abs(toward)**.85
            medial=.007*t*t
            x=sign*(.12-medial)+lateral*width*factor
            dome = .007*np.exp(-((z-.043)/.023)**2)*t**.6*lateral*lateral
            r.append((x,y,max(0.,z-dome)))
        return r
    rows=[row(*r) for r in rings]
    part.grid(rows[:5],mats['boots'],weighting,uv=atlas_uv('trim',swatch=0))
    part.grid(rows[4:],mats['boots'],weighting,uv=atlas_uv('boot'))
    # A stitched rand picks up a narrow highlight around the sole.
    rim = [V(p) for p in rows[3]]
    piping(part,rim+[rim[0]],.0013,mats['boots'],weighting,1,n=3)
    # Contrasting round laces cross five times over the raised tongue.
    boot_z=[r[0] for r in rings]
    boot_y=[r[1] for r in rings]
    def surface_y(z,x):
        f=np.interp(z,boot_z,boot_y)
        rear=np.interp(z,boot_z,[r[2] for r in rings])
        w=np.interp(z,boot_z,[r[3] for r in rings])
        # Invert the exact section near the laces. Offset just past the upper.
        c=sqrt(max(0,1-(abs(x)/(1.07*w))**(2/.91)))
        return .5*(f+rear)+.5*(f-rear)*c**.85+.001
    for k in range(5):
        for flip in (-1,1):
            line=[]
            for t in (0,.34,.70,1):
                z=.055+.0132*(k+t)
                x=flip*(2*t-1)*(.015+.004*(1-t))
                y=surface_y(z,x)+.0033*sin(pi*t)+(.0013 if flip>0 else 0)
                line.append((sign*(.115+x),y,z))
            piping(part,line,.0021,mats['boots'],weighting,1,n=4)


def make_body(side_width=False):
    mats=make_materials(side_width)
    part=Part('DRIVER:BODY')
    coat(part,mats)
    waist(part,mats)
    for side,sign in [('L',-1),('R',1)]:
        trousers(part,mats,side,sign)
        sleeve(part,mats,side,sign)
        shoe(part,mats,side,sign)
    shoulder_tapes(part,mats,side_width)
    obj=part.finish()
    # Weld the matching boundary of the two trouser panels. UVs remain
    # face-corner data, so the side stripe can continue over the sewn edge.
    import bmesh
    bm=bmesh.new()
    bm.from_mesh(obj.data)
    seam=[v for v in bm.verts if .78<v.co.z<1.032]
    bmesh.ops.remove_doubles(bm,verts=seam,dist=.000005)
    bmesh.ops.recalc_face_normals(bm,faces=bm.faces[:])
    bm.to_mesh(obj.data)
    bm.free()
    obj.data.update()
    return obj
