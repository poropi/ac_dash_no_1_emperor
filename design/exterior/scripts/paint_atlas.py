"""Rasterize original lettering and masks onto the metric developments."""
import sys,json
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageFilter
out=Path(sys.argv[1])
charts=json.load(sys.stdin)
N=3072
# sRGB channel medians of unmarked 9 × 9 px areas in the concept views.
# The stripe masks below keep their original widths and vehicle coordinates.
white=(242,235,233)          # front, (666,574), sunlit bonnet shoulder
nose_red=(222,57,60)         # front, (699,571)
nose_gold=(252,179,46)       # front, (746,585)
stripe_orange=(241,141,4)    # side_left, (1362,196), broad orange on the fin
wing_red=(220,66,83)         # front, (918,176)
wing_gold=(253,178,54)       # front, (680,177)
flank_red=(198,23,44)        # side_left, (710,555)
flank_orange=(213,68,47)     # side_left, (1020,525), return inside the chevron
flank_gold=(252,169,26)      # side_left, (904,547)
fin_red=(188,21,33)          # side_left, (1238,198)
fin_orange=(236,128,9)       # side_left, (1387,197)
ink=(22,24,29)
atlas=Image.new('RGB',(N,N),white)
layout=Image.new('RGB',(N,N),(28,33,37))
draw=ImageDraw.Draw(layout)
font=ImageFont.truetype('/System/Library/Fonts/ヒラギノ角ゴシック W6.ttc',31)
small=ImageFont.truetype('/System/Library/Fonts/ヒラギノ角ゴシック W4.ttc',22)

# Original signwriter outlines in a unit cell, y down. Counters are negative space.
outlines={
'4':([(.57,.03),(.91,.03),(.78,.60),(.98,.60),(.93,.76),(.74,.76),(.69,.97),(.38,.97),(.43,.76),(.01,.76),(.055,.60)], [[(.47,.60),(.54,.30),(.24,.60)]]),
'9':([(.12,.22),(.26,.07),(.43,.02),(.80,.02),(.95,.12),(.98,.26),(.84,.78),(.69,.93),(.49,.98),(.17,.98),(.04,.88),(.04,.77),(.33,.77),(.37,.82),(.49,.82),(.57,.75),(.62,.59),(.45,.66),(.22,.65),(.09,.54),(.07,.43)], [[(.42,.27),(.37,.42),(.40,.48),(.53,.48),(.65,.40),(.69,.24),(.65,.19),(.52,.19)]]),
'6':([(.15,.29),(.28,.10),(.48,.02),(.83,.02),(.96,.13),(.96,.23),(.68,.23),(.63,.18),(.50,.19),(.42,.30),(.38,.40),(.54,.34),(.76,.34),(.90,.43),(.92,.55),(.84,.79),(.70,.93),(.52,.98),(.19,.98),(.05,.89),(.02,.73)], [[(.36,.62),(.33,.77),(.38,.82),(.50,.82),(.59,.73),(.64,.58),(.60,.52),(.47,.53)]]),
'1':([(.05,.22),(.24,.18),(.39,.08),(.45,.01),(.74,.01),(.75,.79),(.79,.89),(.91,.91),(.93,.96),(.22,.96),(.23,.91),(.36,.88),(.39,.78),(.38,.28),(.13,.38)],[])}
def lettering(seq):
    h=420; w=round(420*len(seq)*.86)
    mask=Image.new('L',(w,h)); d=ImageDraw.Draw(mask)
    for i,digit in enumerate(seq):
        outer,holes=outlines[digit]
        def pts(poly):return [((i+u)*w/len(seq),v*h) for u,v in poly]
        d.polygon(pts(outer),fill=255)
        for hole in holes:d.polygon(pts(hole),fill=0)
    border=mask.filter(ImageFilter.MaxFilter(11))
    return np.asarray(mask),np.asarray(border)
numbers={s:lettering(s) for s in ('1','496')}

def point_in(x,y,poly):
    inside=np.zeros_like(x,dtype=bool)
    for (a,b),(c,d) in zip(poly,poly[1:]+poly[:1]):
        if b!=d:inside^=((b>y)!=(d>y))&(x<(c-a)*(y-b)/(d-b)+a)
    return inside

def color(kind,x,y,z):
    rgb=np.zeros(x.shape+(3,),dtype=np.uint8);rgb[:]=white
    if kind in ('hood','blade','cheek','deck'):
        red,gold=(wing_red,wing_gold) if kind=='blade' else (nose_red,nose_gold)
        if kind=='blade':width=np.full(x.shape,.365)
        else:width=np.clip(.092+(1.43-y)*.139,.092,.234)
        for threshold,col in [(1,red),(.68,stripe_orange),(.57,gold)]:
            rgb[np.abs(x)<width*threshold]=col
    if kind=='flank':
        for poly,col in [
          ([(-.65,.86),(.41,.587),(-.14,.452),(-.03,.341),(-.58,.341)],flank_red),
          ([(-.59,.817),(.23,.591),(-.27,.449),(-.12,.345),(-.56,.346)],flank_orange),
          ([(-.55,.789),(.180,.589),(-.405,.466),(-.24,.349),(-.53,.349),(-.55,.453),(-.17,.572),(-.55,.657)],flank_gold),
          ([(-.56,.650),(-.283,.568),(-.56,.493)],white)]:
            rgb[point_in(y,z,poly)]=col
    if kind=='fin':
        t=-y-.67*(z-1.014)
        rgb[t>.568]=fin_red
        rgb[t>.695]=fin_orange
        rgb[t>.742]=stripe_orange
        rgb[t>.99]=fin_red
    if kind in ('fin','hood'):
        if kind=='hood':
            u=(-x+.168)/.336; v=(y-.759)/.199; key='496'
        else:
            u=(-y-.814)/.202
            if float(np.mean(x))>0:u=1-u
            v=(1.322-z)/.255;key='1'
        m,b=numbers[key]; h,w=m.shape
        ok=(u>=0)&(u<1)&(v>=0)&(v<1)
        xx=np.clip((u*w).astype(int),0,w-1);yy=np.clip((v*h).astype(int),0,h-1)
        rgb[ok&(b[yy,xx]>0)]=(252,245,221)
        rgb[ok&(m[yy,xx]>0)]=ink
    # Fine gravel marks and road film are synthesised in metres across sheet seams.
    edge=np.clip((.52-z)/.18,0,1) if kind in ('flank','cheek','hood') else np.zeros_like(x)
    gx=np.floor(x*530);gy=np.floor(y*530);gz=np.floor(z*530)
    salt=np.sin(gx*53.719+gy*17.37+gz*31.128)*43758.5453
    speckle=salt-np.floor(salt)
    broad=(.5+.5*np.sin(y*16+z*8)*np.sin(z*31-x*12))
    film=.09*edge*broad+(speckle<(.012+.073*edge*edge))*(.06+edge*.25)
    return np.clip(rgb*(1-film[...,None])+np.array([107,92,76])*film[...,None],0,255).astype('uint8')

# A small gutter on the paint image avoids a white seam during mip filtering.
buffer=np.asarray(atlas).copy()
covered=np.zeros((N,N),bool)
for c in charts:
    uv=np.asarray(c['uv'])*[N,-N]+[0,N]
    points=np.asarray(c['xyz'])
    edges={}
    for face in c['faces']:
        a,b,d=uv[face]
        xmin,ymin=np.maximum(0,np.floor(np.min([a,b,d],axis=0)).astype(int))
        xmax,ymax=np.minimum(N-1,np.ceil(np.max([a,b,d],axis=0)).astype(int))
        yy,xx=np.mgrid[ymin:ymax+1,xmin:xmax+1]
        xx=xx+.5; yy=yy+.5
        det=(b[0]-a[0])*(d[1]-a[1])-(b[1]-a[1])*(d[0]-a[0])
        v=((xx-a[0])*(d[1]-a[1])-(yy-a[1])*(d[0]-a[0]))/det
        w=((b[0]-a[0])*(yy-a[1])-(b[1]-a[1])*(xx-a[0]))/det
        yes=(v>=-1e-8)&(w>=-1e-8)&(v+w<=1+1e-8)
        world=points[face[0]]+(points[face[1]]-points[face[0]])*v[...,None]+(points[face[2]]-points[face[0]])*w[...,None]
        region=buffer[ymin:ymax+1,xmin:xmax+1];region[yes]=color(c['kind'],*np.moveaxis(world,-1,0))[yes]
        covered[ymin:ymax+1,xmin:xmax+1]|=yes
        draw.polygon([tuple(uv[i]) for i in face],fill=(58,76,81))
        for i,j in zip(face,face[1:]+face[:1]):
            key=tuple(sorted((i,j)));edges[key]=edges.get(key,0)+1
    for (i,j),count in edges.items():
        if count==1:draw.line([tuple(uv[i]),tuple(uv[j])],fill=(167,224,211),width=3)
from scipy.ndimage import distance_transform_edt
dist,idx=distance_transform_edt(~covered,return_indices=True)
pad=(~covered)&(dist<=6)
buffer[pad]=buffer[idx[0][pad],idx[1][pad]]
Image.fromarray(buffer).save(out/'paint_livery.png')
# Put names on the islands, using a callout only where a folded return is too narrow.
# The canvas is the exact UV square, suitable as an overlay in a paint application.
for n,c in enumerate(charts,1):
    uv=np.array(c['uv'])*[N,-N]+[0,N]
    widths=np.ptp(uv,axis=0)
    fs=max(c['faces'],key=lambda f:abs(np.linalg.det(np.array([uv[f[1]]-uv[f[0]],uv[f[2]]-uv[f[0]]]))))
    center=(np.mean(uv[fs],axis=0) if min(widths)<170 else (uv.min(axis=0)+uv.max(axis=0))/2)
    if c['name']=='Scuttle bridge':
        end=(center[0]+235,center[1]-48)
        draw.line([tuple(center),end],fill=(194,225,219),width=2)
        center=(end[0]+50,end[1])
    f=font if min(widths)>155 else small
    draw.text(tuple(center),c['label'],fill=(246,248,233),font=f,stroke_width=3,stroke_fill=(32,46,50),anchor='mm')
draw.text((N-36,39),'塗装 UV 配置図　｜　0–1　／　3072 px',font=font,fill=(205,222,222),anchor='ra')
layout.save(out/'uv_paint_layout.png')
