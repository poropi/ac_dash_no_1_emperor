"""Footwell, pressed aluminium tread, inner panels and tubular intrusion bars."""
from mathutils import Vector as V
from fabrication import X,Y,Z,rounded_rect


PAN = .362 * 1.30
TREAD_TOP = (.3621 + .00145) * 1.30


def cabin(g):
    base=[(-.295,-.455),(.295,-.455),(.319,-.365),(.319,.478),
          (.243,.558),(.178,.638),(-.178,.638),(-.243,.558),(-.319,.478),(-.319,-.365)]
    g.plate('Footwell | aluminium pan','checker',(0,0,.362),X,Y,base,.004)
    # Raised, coined lozenges. Alternating pairs give a four-way checker pattern.
    for j in range(47):
        y=-.433+j*.0225
        half=.303 if y<.477 else .309-(y-.477)*.85
        for i in range(-10,11):
            x=.0305*i+.009*(j%2)
            if abs(x)>.157 and y<.47 or y>.34:
                if abs(x)+.015>half: continue
                slope=1 if (i+j)%2 else -1
                along=V((.74,slope*.673,0))
                across=V((-.673*slope,.74,0))
                for d in [-.0032,.0032]:
                    c=V((x,y,.3621))+across*d
                    ring=[c+along*a+across*b for a,b in [(-.010,0),(-.006,.0016),(.006,.0016),(.010,0),(.006,-.0016),(-.006,-.0016)]]
                    g.loft('Footwell | stamped treads','checker_high',[ring,[c+(p-c)*.78+Z*.00145 for p in ring]])
    for name in ('Footwell | aluminium pan', 'Footwell | stamped treads'):
        vertices = g.parts[name][0]
        vertices[:] = [V(point) * 1.30 for point in vertices]
    foot_enclosure(g)
    for s in [-1,1]:
        # Rolled upper white return and charcoal lower toe kick.
        stations=[(-.443,.644),(-.415,.682),(-.220,.699),(.19,.697),(.409,.704),(.494,.683)]
        rings=[]
        for y,top in stations:
            rings.append([(s*.317,y,.366),(s*.316,y,.475),(s*.317,y,top-.013),
                          (s*.313,y,top),(s*.316,y,top),(s*.319,y,top-.016),(s*.319,y,.366)])
        # Separate a dark kick panel from the off-white moulded trim.
        g.loft('Liner | enamel side panels','ivory',rings)
        for y in [-.374,-.201,.034,.292,.458]:
            for z in [.536,.665]:
                g.bolt('Liner | rivets',(s*.316,y,z),-X*s,.0031)
        g.box('Liner | lower kick strips','composite',(s*.314,.012,.426),(.008,.90,.122),.004)
        # These inboard bars are distinct from the existing outer roll hoop.
        pts=[(s*.287,-.427,.601),(s*.291,-.380,.612),(s*.291,.315,.623),(s*.292,.458,.638)]
        g.tube('Cage | door bars','frame',pts,.018,18)
        g.tube('Cage | knee braces','frame',[(s*.291,-.360,.612),(s*.293,-.063,.461),(s*.294,.052,.405)],.014,14)
        g.tube('Cage | knee braces','frame',[(s*.293,.062,.405),(s*.294,.314,.623)],.014,14)
        for y,z in [(-.427,.601),(.458,.638)]:
            g.lathe('Cage | side mounts','gunmetal',(s*.286,y,z),X*s,[(0,.024),(.026,.024)],20)
        g.tube('Cage | scuttle uprights','frame',[(s*.292,.452,.635),(s*.292,.466,.400)],.014,14)
        for y,z in [(-.360,.612),(.314,.623)]:
            g.lathe('Cage | reinforcement sleeves','frame',(s*.291,y-.011,z),Y,[(0,.0188),(.003,.0198),(.020,.0198),(.023,.0188)],18)
        # The inner flange follows the rake, ending below the exterior roof.
        pts=[V((s*.308,.493,.741)),V((s*.303,.462,.765)),V((s*.289,.337,.836)),
             V((s*.266,.169,.916)),V((s*.235,-.019,1.008))]
        path=[]
        pts=[p-X*(s*.018) for p in pts]
        for p in pts:
            path.append([p+V((s*a,b,c)) for a,b,c in [(-.007,-.003,0),(.008,.002,.009),(.010,.009,.007),(-.006,.003,-.003)]])
        g.loft('Canopy | inner clamping flanges','rubber',path)
        for p in pts[1:]:
            g.bolt('Canopy | inner retaining screws',p+V((-s*.003,-.002,0)),V((-s*.73,-.47,-.49)),.003)
    g.box('Bulkhead | seat back closure','dash',(0,-.487,.581),(.582,.006,.432),.006)
    # These parts are fixed to the original outer body and share its world origin.
    for name, (vertices, *_) in g.parts.items():
        if name.startswith(('Liner |', 'Cage |', 'Canopy |', 'Bulkhead |')):
            vertices[:] = [V(point) * 1.30 for point in vertices]


def foot_enclosure(g):
    from controls import PEDAL_FACES
    pad = V(PEDAL_FACES[2][1])
    end = pad.y + .104
    # The entry shares the cut outline of the enlarged pan. The pedal end is
    # human-width. The bottom rises before the final-drive housing underneath.
    sections = [
        (.478*1.30,.319*1.30,PAN,.871,.910),
        (.558*1.30,.243*1.30,PAN,.838,.865),
        (.638*1.30,.178*1.30,PAN,.784,.803),
        (.884,.178,.490,.749,.768),
        (.950,.166,.521,.724,.742),
        (1.002,.162,.548,.711,.725),
        (end,.162,.550,.687,.702),
    ]
    floor = []
    lid = []
    for y,w,z,edge,crown in sections:
        if y >= .638*1.30:
            floor.append([(-w,y,z),(w,y,z),(w,y,z-.003),(-w,y,z-.003)])
        lid.append([(-w,y,edge),(0,y,crown),(w,y,edge),(w,y,edge+.003),
                    (0,y,crown+.003),(-w,y,edge+.003)])
    g.loft('Footwell | raised heel plate','checker',floor)
    g.loft('Footwell | scuttle underside','dash',lid)
    for sign in (-1,1):
        walls=[]
        for y,w,z,edge,_ in sections:
            x=w*sign
            walls.append([(x,y,z-.003),(x,y,edge+.003),
                          (x-sign*.003,y,edge+.003),(x-sign*.003,y,z-.003)])
        g.loft('Footwell | toe box sides','composite',walls)
    y,w,z,edge,crown=sections[-1]
    end=[(-w,y,z-.003),(w,y,z-.003),(w,y,edge+.003),(0,y,crown+.003),(-w,y,edge+.003)]
    g.loft('Footwell | front bulkhead','dash',[end,[(x,y+.003,z) for x,y,z in end]])
    for x in (-.124,-.100,-.076,-.052,.052,.076,.100,.124):
        for (y1,_,z1,*_),(y2,_,z2,*_) in zip(sections[2:],sections[3:]):
            along=V((0,y2-y1,z2-z1)).normalized()
            centre=V((x,(y1+y2)/2,(z1+z2)/2)) + X.cross(along)*.001
            g.plate('Footwell | heel swages','checker_high',centre,X,along,
                    rounded_rect(.004,(y2-y1)*.77,.002,2),.001)
