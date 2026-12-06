"""Driver controls. Steering geometry is expressed in the mount's local frame."""
from math import sin,cos,pi,radians
import sys
from mathutils import Vector as V, Quaternion
from fabrication import X,Y,Z,TAU,rounded_rect,circle

# 軸は STEER_HR のローカル +Z、前方へ進むにつれて低くなる。
HUB=V((0,.3851,.9744))
STEERING_RAKE=radians(4.5)
if '--close-reach' in sys.argv:
    HUB=V((0,.335,1.012))
    STEERING_RAKE=0.
AXIS=V((0,cos(STEERING_RAKE),-sin(STEERING_RAKE)))
DASH_UP=V((0,.27,1)).normalized()
DASH_FRONT=X.cross(DASH_UP)
BOARD=V((0,.556,1.017))
RIM_RADIUS=.1617


def wheel(g):
    width=RIM_RADIUS; rings=[]
    for j in range(96):
        a=TAU*j/96
        radial=X*cos(a)-Y*sin(a)
        radius=width
        rings.append([radial*(radius+.0135*cos(TAU*k/14))+Z*(.0156*sin(TAU*k/14)) for k in range(14)])
    g.loft('Handwheel | hide grip','leather',rings,True,True)
    seam=[]
    for i in range(97):
        a=TAU*i/96
        radial=X*cos(a)-Y*sin(a)
        seam.append(radial*(width-.011)+Z*.0082)
    # Continuous folded seam at the rear-inside quadrant, and the two rows of saddle stitches.
    g.tube('Handwheel | grip welt','piping',seam,.0010,6)
    for i in range(92):
        a=TAU*i/92
        for side in [-1,1]:
            stitch=[]
            for f in [0,1]:
                t=a+.020*f
                rad=X*cos(t)-Y*sin(t)
                stitch.append(rad*(width-.0127+side*.00065)+Z*(.006+side*(.001+f*.001)))
            g.tube('Handwheel | saddle stitch','stitch',stitch,.00055,5)
    outline=[(.156,-.017),(.156,.022),(.105,.018),(.071,.023),(.050,.031),
             (.032,.040),(.018,.045),(-.018,.045),(-.032,.040),(-.05,.031),
             (-.071,.023),(-.105,.018),(-.156,.022),(-.156,-.017),
             (-.101,-.020),(-.072,-.024),(-.050,-.030),(-.034,-.044),
             (-.024,-.065),(-.018,-.149),(.018,-.149),(.024,-.065),
             (.034,-.044),(.050,-.030),(.072,-.024),(.101,-.020)]
    holes=[]
    for s in [-1,1]:
        holes.extend([circle(.0108,24,.071*s,-.001),circle(.0086,24,.108*s,-.001)])
    holes.extend([circle(.0100,24,0,-.071),circle(.0083,24,0,-.107)])
    g.plate('Handwheel | drilled spider','brushed',(0,0,-.002),X,-Y,outline,.0048,holes)
    for a in [0,pi,1.5*pi]:
        radial=X*cos(a)-Y*sin(a)
        tangent=X*(-sin(a))-Y*cos(a)
        rows=[]
        for r,w,d in [(.137,.019,.007),(.144,.0195,.011),(.151,.020,.014),(.160,.019,.015)]:
            rows.append([radial*r+tangent*(w*x)+Z*(d*y) for x,y in
                         [(-1,-.6),(-.86,-1),(.86,-1),(1,-.6),(1,.6),(.86,1),(-.86,1),(-1,.6)]])
        g.loft('Handwheel | grip collars','leather',rows,True)
    g.lathe('Handwheel | boss','gunmetal',(0,0,0),Z,[(.004,.040),(.014,.041),(.022,.034),(.038,.025)],48)
    g.lathe('Handwheel | horn push','rubber',(0,0,0),-Z,[(.002,.031),(.007,.031),(.010,.029),(.011,.026)],48)
    for j in range(6):
        a=TAU*j/6+pi/2
        pos=V((cos(a)*.0385,-sin(a)*.0385,-.0023))
        g.lathe('Handwheel | screw seats','gunmetal',pos,-Z,[(0,.0063),(.0005,.0061)],18)
        g.bolt('Handwheel | socket screws',pos-Z*.0005,-Z,.0047)
    g.lathe('Column | splined shaft','gunmetal',HUB,AXIS,[(.035,.021),(.069,.021),(.074,.017),(.122,.017)],28)
    g.lathe('Column | bellows','rubber',HUB,AXIS,[(.059+i*.0028,.023 if i%2 else .018) for i in range(15)],28)
    start=HUB+AXIS*.102
    g.lathe('Column | saddle','satin',start,AXIS,[(0,.025),(.020,.025)],24)
    joint=HUB+AXIS*.122
    g.lathe('Column | universal joint','gunmetal',joint-X*.019,X,[(0,.011),(.038,.011)],20)
    g.tube('Column | intermediate shaft','gunmetal',[joint,(0,.66,.869)],.011,20)
    for side in (-1,1):
        g.tube('Column | support','gunmetal',[start+X*(side*.02),(side*.055,.572,.939)],.008)


def panel(g):
    # スイッチ台も計器も全幅で同一平面。高さだけ左右へ緩く落とす。
    top=[(0,.084),(.07,.082),(.15,.071),(.23,.053),(.30,.057),(.34,.043),(.363,.007)]
    xs=sorted({x*side for x,_ in top for side in (-1,1)})
    def height(x):
        ax=abs(x)
        for (a,za),(b,zb) in zip(top,top[1:]):
            if ax<=b:
                return za+(zb-za)*(ax-a)/(b-a)
    loc=lambda x,h: BOARD+x*X+h*DASH_UP
    tray=[]; rear=[]; outline_top=[]; outline_bottom=[]
    for x in xs:
        h=height(x)
        bottom=-.084+.016*max(0,(abs(x)-.30)/.063)
        u,d=loc(x,h),loc(x,bottom)
        tray.append([u,d,d-DASH_FRONT*.014,u-DASH_FRONT*.014])
        rear.append([u-DASH_FRONT*.014,d-DASH_FRONT*.014,
                     loc(x,bottom+.009)+Y*.091,loc(x,h-.017)+Y*.091])
        outline_top.append(u+DASH_FRONT*.0009)
        outline_bottom.append(d+DASH_FRONT*.0009)
    g.loft('Fascia | folded instrument tray','dash',tray)
    g.loft('Fascia | back enclosure','composite',rear)
    shelf=[]
    for x in xs:
        h=height(x)
        front=loc(x,h)-DASH_FRONT*.014
        back=V((x,.693,front.z-.040))
        shelf.append([front,back,back-Z*.004,front-Z*.004])
    g.loft('Fascia | glare shelf','dash',shelf)
    path=outline_top+list(reversed(outline_bottom))+[outline_top[0]]
    g.tube('Fascia | edge bead','rubber',path,.0024,8)
    for x,h in [(-.304,-.064),(.304,-.064),(-.298,.012),(.298,.012),
                (-.197,.045),(.197,.045),(-.069,.065),(.069,.065),(-.119,-.065),(.119,-.065)]:
        g.bolt('Fascia | captive fasteners',loc(x,h)+DASH_FRONT*.001,DASH_FRONT,.0034)
    for x in [-.310,-.280,.291,.316,.341]:
        o=loc(x,-.028 if x>0 else -.019)
        g.lathe('Switches | mounting rings','satin',o,DASH_FRONT,[(0,.0072),(.001,.0072),(.002,.0061)],18)
        g.lathe('Switches | toggle nuts','fastener',o+DASH_FRONT*.0018,DASH_FRONT,[(0,.0058),(.0026,.0058)],6)
        g.lathe('Switches | black bushings','rubber',o+DASH_FRONT*.004,DASH_FRONT,[(0,.004),(.002,.004)],12)
        p=o+DASH_FRONT*.005
        g.tube('Switches | toggle levers','satin',[p,p+DASH_FRONT*.008-DASH_UP*.003,p+DASH_FRONT*.016-DASH_UP*.009,p+DASH_FRONT*.017-DASH_UP*.0095],[.0019,.0018,.0026,.0018],12)
        g.lathe('Switches | index marks','ivory',o+DASH_UP*.013,DASH_FRONT,[(0,.0015),(.00035,.0015)],12)
    o=loc(-.341,-.019)
    g.plate('Isolator | mounting flange','gunmetal',o,X,DASH_UP,rounded_rect(.028,.052,.004),.0025)
    for h in [-.019,.019]: g.bolt('Isolator | pivot screws',o+DASH_UP*h,DASH_FRONT,.0028)
    g.lathe('Isolator | hinge','satin',o+DASH_FRONT*.006+DASH_UP*.013-X*.011,X,[(0,.005),(.022,.005)],14)
    shape=[(-.009,.015),(.009,.015),(.011,-.014),(.009,-.019),(-.009,-.019),(-.011,-.014)]
    g.loft('Isolator | red safety cover','red',[[o+X*x+DASH_UP*h+DASH_FRONT*(d+(.015-h)*.22) for x,h in shape] for d in [.005,.013]])
    g.tube('Isolator | underside tab','rubber',[o-DASH_UP*.021+DASH_FRONT*.009,o-DASH_UP*.027+DASH_FRONT*.010],.0035,12)


def shift(g):
    x=.238
    g.box('Selector | foundation','gunmetal',(x,.358,.486),(.076,.215,.026),.006)
    rings=[]
    for y,z,w,l in [(.358,.495,.077,.207),(.356,.551,.071,.192),(.355,.561,.067,.185)]:
        rings.append([V((x+a,y+b,z)) for a,b in rounded_rect(w,l,.008)])
    # Sleeve and the recessed channel are joined at a rim with a real through-slot.
    hole=rounded_rect(.016,.118,.007)
    rings.append([V((x+a,.355+b,.561)) for a,b in rounded_rect(.016,.118,.007)])
    rings.append([V((x+a,.355+b,.540)) for a,b in rounded_rect(.016,.118,.007)])
    g.loft('Selector | gate housing','gunmetal',rings)
    g.plate('Selector | brushed gate plate','brushed',(x,.355,.564),X,Y,rounded_rect(.068,.184,.008),.0028,[hole])
    g.box('Selector | channel bed','recess',(x,.355,.542),(.014,.115,.004),.001)
    for d in [-1,1]:
        for e in [-1,1]: g.bolt('Selector | cover screws',(x+d*.024,.355+e*.078,.5642),Z,.0034)
    start=V((x,.349,.547)); end=V((x-.006,.410,.826))
    axis=(end-start).normalized()
    g.lathe('Selector | steel lever','satin',start,axis,[(0,.0052),(.040,.006),(.139,.0065),((end-start).length-.015,.0060)],20)
    g.lathe('Selector | locknut','fastener',end-axis*.026,axis,[(0,.0076),(.006,.0076)],6)
    radius=.021
    g.lathe('Selector | polished knob','chrome',end,axis,
            [(radius*cos(pi*j/16),max(.0005,radius*sin(pi*j/16))) for j in range(16,-1,-1)],36)


# World-space centre of the driver-facing plate, width and height (metres).
PEDAL_FACES = (
    ('Clutch', (-.08699808, .96379480, .57210439), .050, .078),
    ('Brake', (0, .974, .557), .052, .067),
    ('Throttle', (.08799840, .96471207, .58010446), .043, .105),
)


def pedals(g):
    for (name,centre,w,h),yaw in zip(PEDAL_FACES,(17.,0.,-14.5)):
        orientation=Quaternion(Z,yaw*pi/180) @ Quaternion(X,9*pi/180)
        across, up, normal=[orientation @ v for v in (X,Y,Z)]
        p=V(centre)
        holes=[circle(.0044,10,dx,dy) for dx in [-.009,.009] for dy in [-.021,0,.021]]
        if name=='Throttle': holes += [circle(.004,10,dx,.038) for dx in [-.009,.009]]
        g.plate(name+' | perforated pedal','brushed',p,across,up,rounded_rect(w,h,.006),.004,holes)
        # Roughened edge inserts sit flush with the tread face.
        for d in [-1,1]:
            for j in range(6):
                a=p+across*d*(w/2-.005)+up*(j-2.5)*.0095-normal*.0012
                g.tube(name+' | raised grips','satin',[a-up*.001,a+up*.001],.0012,6)
        pivot=p+up*.060
        pivot.z=.560
        g.tube(name+' | lever','gunmetal',[pivot,p-normal*.009], [.006,.007],12)
        g.lathe(name+' | pivot','satin',pivot-across*.016,across,[(0,.006),(.032,.006)],18)
        for d in [-1,1]:
            g.box(name+' | pivot clevis','satin',pivot+across*d*.015-Z*.004,(.005,.015,.016),.001)
    g.box('Pedal box | plinth','dash',(0,1.020,.551),(.244,.071,.007),.003)
