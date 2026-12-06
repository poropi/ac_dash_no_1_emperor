"""実際の目から、計器・操作部・下リムを見通す光線を調べる。"""
from mathutils import Vector
import numpy as np

def inspect(eye, hub, cabin, suit, gloves):
    parts = {s.name:s for s in cabin}
    opaque = [s for s in cabin if not s.name.endswith("shallow domed crystal")]
    def visible(points, obstacles):
        count = 0
        for pt in points:
            direction = Vector(pt)-eye
            if not any(o.bvh.ray_cast(eye, direction, direction.length-.00002)[0] is not None for o in obstacles):
                count += 1
        return {"visible":count, "tested":len(points)}
    result = {}
    for tag in ("Oil","Rpm","Temp","Fuel"):
        scale = parts[tag+" printed scale"]
        # Test face area, including the centre of the print, on a uniform disk grid.
        pivot = (scale.hi+scale.lo)*.5
        radius = (scale.hi[0]-scale.lo[0])*.49
        up=Vector((0,.27,1)).normalized()
        pts = [Vector(pivot)+Vector((x,0,0))*radius+up*(y*radius) for x in np.linspace(-1,1,17)
               for y in np.linspace(-1,1,17) if x*x+y*y <= 1.]
        obstacles = [s for s in opaque if not s.name.startswith(tag+" ")]
        result[tag] = visible(pts,obstacles+[suit,gloves])
    lever = parts["Switches | toggle levers"]
    centers = lever.triangles.mean(axis=1)
    obstacles = [s for s in opaque if s is not lever]+[suit,gloves]
    # There are five disconnected levers. Each has a constant centre X.
    for i,group in enumerate(np.split(np.argsort(centers[:,0]),
                                     np.flatnonzero(np.diff(np.sort(centers[:,0]))>.006)+1)):
        result["toggle_"+str(i+1)] = visible(centers[group],obstacles)
    switch = parts["Isolator | red safety cover"]
    result["isolator"] = visible(switch.triangles.mean(axis=1),[s for s in opaque if s is not switch]+[suit,gloves])
    for name,key in (("Handwheel | hide grip","lower_rim"),("Handwheel | drilled spider","lower_spoke")):
        centers=parts[name].triangles.mean(axis=1)
        local=(centers-np.array(hub.translation)) @ np.asarray(hub)[:3,:3]
        pts=centers[local[:,1] > (.04 if key=="lower_spoke" else .002)]
        result[key]=visible(pts,[suit])
    for name,key in (("Selector | polished knob","shift_knob"),
                     ("Harness | rotary buckle","buckle")):
        part=parts[name]
        points=part.triangles.mean(axis=1)
        # 自分自身の裏面も遮蔽に含め、運転手から直接見える表面だけを数える。
        result[key]=visible(points,opaque+[suit,gloves])
    return result
