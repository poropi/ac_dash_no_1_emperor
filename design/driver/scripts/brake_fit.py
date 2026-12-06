"""同時に左クラッチ・右ブレーキを踏んだときの、実スーツ・靴の静的検査。"""
from pathlib import Path
from math import radians
import json
import sys

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1] / 'cockpit/scripts')]
from fit_render import setup, RIG, MESHES, RENDERS
from seated_pose import Joints
from controls import PEDAL_FACES
from clearance import Surface
from real_clearance import garment_regions, measuring
import bpy
import numpy as np
from mathutils import Vector, Quaternion


def brake_measurements(cockpit):
    joints = Joints(bpy.data.objects[RIG])
    # 左は踏面に沿って靴のつま先を21度内へ。左右の位置微調整は靴自身の横軸で指定する。
    placements = (('L', -1, PEDAL_FACES[0], -.016, 17., -21.),
                  ('R',  1, PEDAL_FACES[1],  .001,  0.,   0.))
    contact_points = {}
    for side, sign, face, across, plate_yaw, foot_yaw in placements:
        plate = Quaternion((0, 0, 1), radians(plate_yaw)) @ Quaternion((1, 0, 0), radians(9))
        turn = plate @ Quaternion((0, 0, 1), radians(foot_yaw))
        contact = Vector(face[1]) + turn @ Vector((across, 0, 0))
        contact_points[face[0]] = [round(v, 7) for v in contact]
        sole_reference = Vector((sign*.119, .100, 0))
        ankle = contact + turn @ (joints.bone('Hill_'+side).bone.head_local - sole_reference
                                  + Vector((0, 0, .000001)))
        joints.solve('Leg_'+side, 'Shin_'+side, 'Hill_'+side, ankle, Vector((sign*.12, 0, 1)), turn)
    deps = bpy.context.evaluated_depsgraph_get()
    obj = bpy.data.objects[MESHES[0]]
    suit = Surface(obj,deps)
    idx = suit.indices
    left = np.array([v.co.x for v in obj.data.vertices])[idx].mean(axis=1) < 0
    categories = [obj.vertex_groups[max(v.groups,key=lambda g:g.weight).group].name for v in obj.data.vertices]
    leg = np.array([any(word in c for word in ('RIG_Leg_','RIG_Shin_','RIG_Hill_','RIG_Foot_'))
                    for c in categories])[idx].any(axis=1)
    boot = np.array([obj.data.materials[t.material_index].name.startswith('driver_boot')
                     for t in obj.data.loop_triangles])
    _, sole = garment_regions(obj,suit)
    parts = {o.name: Surface(o,deps) for o in cockpit.values() if o.type=='MESH' and
             o.name.startswith(('Footwell','Clutch','Brake','Throttle','Pedal box'))}
    targets = {'床': [v for n,v in parts.items() if n.startswith('Footwell') and
                    not any(w in n for w in ('toe box','bulkhead','scuttle','sides'))],
               '側壁': [parts['Footwell | toe box sides']],
               '残りの囲い': [v for n,v in parts.items() if n.startswith('Footwell') and
                          any(w in n for w in ('bulkhead','scuttle','toe box')) and 'sides' not in n],
               '台座': [v for n,v in parts.items() if n.startswith('Pedal box')]}
    for name,_,_,_ in PEDAL_FACES:
        targets[name] = [v for n,v in parts.items() if n.startswith(name)]
    rows = {}
    with measuring() as solver:
        for side, mask, tab in (('左', left,'Clutch'),('右',~left,'Brake')):
            limb = solver.tree(suit.triangles[leg & mask])
            for label, surfaces in targets.items():
                if surfaces:
                    tree = solver.tree(np.concatenate([p.triangles for p in surfaces]))
                    rows[side+'脚・靴 / '+label] = round(solver.gap(limb,tree)[0],6)
                    solver.pop()
            bottom = solver.tree(suit.triangles[sole & mask])
            plate = parts[tab+' | perforated pedal'].triangles
            n = np.cross(plate[:,1]-plate[:,0],plate[:,2]-plate[:,0])
            normal = n[np.argmax(np.linalg.norm(n,axis=1))]
            normal = normal/np.linalg.norm(normal)
            if normal[2]<0:
                normal=-normal
            top = (n @ normal) / np.maximum(1.e-20, np.linalg.norm(n,axis=1)) > .99999
            rows[side+'靴底 / 踏面'] = round(solver.gap(bottom,solver.tree(plate[top]))[0],6)
            solver.pop()
            solver.pop()
            solver.pop()
        # suit.py で左右のパンツの筒を一つに縫い合わせる始点は直立時 Z=.758。
        # その上のつながった衣服には、左右の対向面としての距離を定義できない。
        below_crotch = np.array([v.co.z for v in obj.data.vertices])[idx].max(1) < .758
        for label, mask in (('左右の脚・靴（股ぐりより下）', leg & below_crotch), ('左右の靴',boot)):
            a,b = (solver.tree(suit.triangles[mask & m]) for m in (left,~left))
            rows[label] = round(solver.gap(a,b)[0],6)
            solver.pop()
            solver.pop()
    return {"踏み面の靴底基準点_world_m": contact_points, "三角形間の距離_mm": rows}


if __name__ == '__main__':
    scene,cockpit,_=setup()
    result = brake_measurements(cockpit)
    out = RENDERS / "brake_measurements.json"
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
    print(out, result)
