"""Measured-scale grain and painted surfaces. Generated tile images are packed."""
import bpy
import numpy as np

SPECS={
    'cloth':((.010,.011,.016),0,.86),'leather':((.017,.018,.020),0,.50),
    'webbing':((.34,.007,.013),0,.51),'red_edge':((.235,.007,.014),0,.56),
    'red':((.61,.018,.025),.12,.27),'stitch':((.105,.093,.080),0,.69),
    'piping':((.012,.013,.017),0,.56),'composite':((.026,.031,.034),.12,.51),
    'frame':((.028,.033,.037),.72,.31),'gunmetal':((.095,.102,.107),.76,.36),
    'dash':((.028,.031,.035),.19,.64),'rubber':((.012,.014,.017),.05,.61),
    'ivory':((.77,.745,.69),.08,.35),'recess':((.007,.008,.01),.18,.55),
    'satin':((.51,.52,.51),.83,.30),'fastener':((.38,.40,.42),.83,.29),
    'chrome':((.72,.74,.76),.93,.21),'brushed':((.43,.43,.41),.84,.31),
    'checker':((.130,.141,.149),.76,.42),'checker_high':((.245,.255,.26),.80,.35)}


def finish():
    mats={}
    y,x=np.mgrid[:256,:256]
    rng=np.random.default_rng(496)
    grain=rng.random((256,256))
    wave=lambda a: .5+.5*np.cos(2*np.pi*a)
    tiles={
        'woven':.35*wave(x/8)+.31*wave(y/8)+.19*np.cos(np.pi*(x//4+y//4))+.15*grain,
        'selvedge':.68*wave(y/5.3333333)+.16*wave(x/4)+.15*grain,
        'pebble':.60*grain+.21*wave(x/16+.3*np.sin(2*np.pi*y/32))+.16*wave(y/16),
        'brushing':.65*np.tile(rng.random(256)[:,None],(1,256))+.35*grain}
    images={}
    for key,tile in tiles.items():
        rgb=np.clip(tile,0,1).astype(np.float32)
        pixels=np.stack([rgb,rgb,rgb,np.ones_like(rgb)],axis=2)
        im=bpy.data.images.new('interior_'+key+'_relief',width=256,height=256,alpha=False)
        im.colorspace_settings.name='Non-Color'
        im.pixels.foreach_set(pixels.ravel())
        im.pack()
        images[key]=im
    maps={'cloth':('woven',.00035,.26),'webbing':('selvedge',.00026,.27),'leather':('pebble',.00032,.30),
          'dash':('pebble',.00019,.20),'brushed':('brushing',.0001,.16),'checker':('brushing',.00014,.16)}
    for key,(rgb,metal,rough) in SPECS.items():
        m=bpy.data.materials.new('interior_'+key)
        m.diffuse_color=(*rgb,1); m.use_nodes=True
        tree=m.node_tree
        p=tree.nodes.get('Principled BSDF')
        p.inputs['Base Color'].default_value=(*rgb,1)
        p.inputs['Roughness'].default_value=rough
        p.inputs['Metallic'].default_value=metal
        if key in ('cloth','webbing'):
            p.inputs['Sheen Weight'].default_value=.075 if key=='cloth' else .065
        if key in maps:
            tile,dist,strength=maps[key]
            tex=tree.nodes.new('ShaderNodeTexImage');tex.image=images[tile]
            bump=tree.nodes.new('ShaderNodeBump')
            bump.inputs['Strength'].default_value=strength
            bump.inputs['Distance'].default_value=dist
            tree.links.new(tex.outputs['Color'],bump.inputs['Height'])
            tree.links.new(bump.outputs['Normal'],p.inputs['Normal'])
            if key in ('brushed','leather','cloth','webbing'):
                ramp=tree.nodes.new('ShaderNodeValToRGB')
                low,high=ramp.color_ramp.elements
                low.color=tuple(k*.55 for k in rgb)+(1,)
                high.color=tuple(k*1.2 for k in rgb)+(1,)
                tree.links.new(tex.outputs['Color'],ramp.inputs['Fac'])
                tree.links.new(ramp.outputs['Color'],p.inputs['Base Color'])
        mats[key]=m
    return mats
