"""Leather gauntlets. All ten finger tubes follow their individual three joints."""
from math import sin, cos, tau, pi
import bpy
import numpy as np
from driver_geometry import Part, V, rig, mix
from driver_rig import FINGERS, finger_names, finger_path, hand_frame, wrist


def leather():
    # Four vertical UV tiles: palm leather, reinforcement, cuff binding, fingers.
    width, height = 512, 512
    iy, ix = np.mgrid[0:height,0:width]
    tile = iy//128
    u = ix/width
    v = (iy%128)/128
    grain = np.random.default_rng(19).normal(0,2.0,(height,width))
    value = np.choose(tile,[38.,49.,32.,40.]) + grain
    value += 1.25*np.sin(ix*.88+np.cos(iy*.51)) + 1.2*np.cos(iy*.72)
    panel = (tile==1) | (tile==2)
    for edge in (.065,.107,.888,.93):
        line = np.abs(v-edge)
        value -= (line<.012)*panel*10
        value += (line<.008)*panel*(np.cos(u*2*pi*37)>.0)*35
    # Inset pad channels and narrow double seams on finger backs.
    for edge in (.15,.36,.64,.84):
        value -= (tile==3)*(abs(u-edge)<.008)*7
        value += (tile==3)*(abs(u-edge-.013)<.004)*(np.cos(v*2*pi*20)>.05)*17
    holes = ((ix%20-10)**2 + (iy%15-7)**2 < 5)
    value -= holes * (tile==0)*11
    pixels = np.ones((height,width,4),np.float32)
    pixels[:,:,:3] = np.clip(value[:,:,None]+np.array([1.7,.8,0]),0,255)/255
    img = bpy.data.images.new('driver_glove_leather.png',width,height,alpha=False)
    img.pixels.foreach_set(pixels.ravel())
    img.pack()
    mat = bpy.data.materials.new('driver_gloves')
    mat.use_nodes = True
    node = mat.node_tree.nodes.new('ShaderNodeTexImage')
    node.image = img
    bs = mat.node_tree.nodes.get('Principled BSDF')
    mat.node_tree.links.new(node.outputs['Color'],bs.inputs['Base Color'])
    bs.inputs['Roughness'].default_value = .46
    return mat


def make_gloves():
    part = Part('DRIVER:GLOVES')
    mat = leather()

    def uv_tile(tile):
        return lambda i,j,u,v: (u,(tile+.018+.964*v)/4)

    for side,s in [('L',-1),('R',1)]:
        length, across, dorsal = hand_frame(s)
        base = wrist(s)
        hand = rig('HAND_'+side)
        forearm = rig('ForeArm_'+side)
        def profile(stations,weights,tile,segments=20):
            rows = []
            for along,wide,deep,shift,offset in stations:
                center = base + length*along + across*shift + dorsal*offset
                row = []
                for j in range(segments):
                    a = tau*j/segments
                    # The palm is broader and flatter at the distal metacarpals.
                    w = np.sign(cos(a))*abs(cos(a))**.77
                    d = np.sign(sin(a))*abs(sin(a))**.81
                    row.append(center+across*(wide*w)+dorsal*(deep*d))
                rows.append(row)
            part.grid(rows,mat,weights,uv_tile(tile))

        def palm_weights(i,j,p):
            return mix(forearm, hand, [.38,.68,.94,1,1,1,1][i])
        profile([(-.012,.031,.021,0,0),(.000,.030,.022,0,0),
                 (.019,.0295,.019,.001,0),(.039,.035,.020,.002,-.0005),
                 (.062,.039,.017,.0005,0),(.075,.038,.014,0,.0005),
                 (.082,.031,.009,.002,0)],palm_weights,0)
        def cuff_w(i,j,p):
            return mix(forearm,hand,[.05,.06,.10,.26,.48,.52][i])
        profile([(-.042,.034,.026,0,0),(-.040,.036,.028,0,0),
                 (-.034,.036,.0275,0,0),(-.016,.034,.024,0,0),
                 (.000,.032,.023,0,0),(.003,.031,.022,0,0)],cuff_w,2)
        # Short wrist strap recessed under its folded top and bottom edges.
        strap=[]
        for t,bulge in [(0,0),(.12,.0012),(.87,.0012),(1,0)]:
            row=[]
            for j in range(15):
                a = -.15 + 3.33*j/14
                along = -.032+.024*t+.002*sin(a*2)
                row.append(base+length*along+across*(.0355*cos(a))
                           +dorsal*((.027+bulge)*sin(a)))
            strap.append(row)
        part.grid(strap,mat,mix(forearm,hand,.15),uv_tile(1),wrap=False,caps=False)

        for digit,f in enumerate(FINGERS):
            path = finger_path(s,digit)
            names = finger_names(side,f)
            radius = [.0097,.010,.0093,.0081,.0116][digit]
            tubes, weights = [], []
            for k in range(3):
                direction=(path[k+1]-path[k]).normalized()
                w=(across-direction*across.dot(direction)).normalized()
                d=s*direction.cross(w)
                for t,r in ([(0,.84),(.22,1),(.71,.92),(.90,.96)] if k==0 else
                            [(0,.97),(.18,.95),(.66,.85),(.88,.84)] if k==1 else
                            [(0,.88),(.24,.82),(.68,.74),(.89,.59),(1,.23)]):
                    center = path[k].lerp(path[k+1],t)
                    tubes.append([center + radius*r*(w*cos(tau*j/10)+d*.89*sin(tau*j/10))
                                  for j in range(10)])
                    if t<.22:
                        weights.append(mix(names[k-1] if k else hand,names[k],.5+2*t))
                    elif t>.70 and k<2:
                        weights.append(mix(names[k],names[k+1],(t-.70)*1.52))
                    else:
                        weights.append(names[k])
            part.grid(tubes,mat,lambda i,j,p:weights[i],uv_tile(3))
            if digit < 4:
                center = path[0] - length*.008 + dorsal*.011
                # Separate low-profile oval padding over each knuckle.
                rings = []
                for y,scale in [(-.014,.15),(-.011,.75),(-.006,1),(.004,1),(.010,.70),(.012,.22)]:
                    rings.append([center+length*y+scale*(across*.0089*cos(tau*j/10)
                                  + dorsal*.0053*sin(tau*j/10)) for j in range(10)])
                part.grid(rings,mat,mix(hand,names[0],.13),uv_tile(1))
    return part.finish()
