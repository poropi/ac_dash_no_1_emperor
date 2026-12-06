"""04b: 03b の骨で腕を回し、変形評価後の三角形同士を測る。"""
from math import radians

import bpy
import numpy as np
from mathutils import Vector

from clearance import Surface


def arm_regions(obj, suit):
    """袖の前腕/上腕は元の布地の主要スキン重みで分ける。位置は着座後に評価する。"""
    names = [g.name.split(':')[-1] for g in obj.vertex_groups]
    dominant = np.array([names[max(v.groups, key=lambda w: w.weight).group]
                         for v in obj.data.vertices])
    ids = suit.indices
    lower = np.char.startswith(dominant, 'RIG_ForeArm_')
    upper = np.char.startswith(dominant, 'RIG_Arm_') | np.char.startswith(dominant, 'RIG_Clave_')
    forearm = lower[ids].any(axis=1)
    upperarm = upper[ids].any(axis=1) & ~forearm
    # 肩と胴の境界は袖に含める。腹との自明な隣接面を対向面として数えない。
    # 直立時の腰帯は Z=1.003–1.045、胴の胸郭が広がる節は Z=1.210。
    rest_z = np.array([v.co.z for v in obj.data.vertices])
    boot = np.array([obj.data.materials[t.material_index].name.startswith('driver_boot')
                     for t in obj.data.loop_triangles])
    core = ~(forearm | upperarm | boot) & (rest_z[ids].min(axis=1) < 1.210)
    return {'前腕': forearm, '上腕': upperarm}, core


def instrument_parts(cab):
    return [p for p in cab if p.name.startswith(('Fascia', 'Switches', 'Isolator',
             'Rpm ', 'Oil ', 'Temp ', 'Fuel ')) or p.name.startswith('ARROW_')]


def exact_tangent(eye, rim, instrument, car, cab, people):
    """中心鉛直面で実リムの三角形を切り、上下角が最大になる直線を選ぶ。"""
    x, y, z = eye
    vertices = []
    for tri in rim.triangles:
        for a, b in zip(tri, np.roll(tri, -1, axis=0)):
            if abs(a[0]-x) < 1.e-8:
                vertices.append(a)
            elif (a[0]-x)*(b[0]-x) < 0:
                vertices.append(a + (b-a)*((x-a[0])/(b[0]-a[0])))
    if not vertices:
        raise ValueError("目の正中面がリムを通りません")
    top = max(vertices, key=lambda p: (p[2]-z)/(p[1]-y))
    slope = (top[2]-z)/(top[1]-y)
    # 最も出っ張る三角形も含めて、すべての計器盤頂点を接平面と比較する。
    heights = [(float(np.min(z + slope*(p.points[:,1]-y) - p.points[:,2])), p.name)
               for p in instrument]
    gap, part = min(heights)
    road_d = -z/slope if slope < 0 else None
    ray = Vector((0, 1, slope)).normalized()
    # 理想の接線上ではリム自身の接触のみ許す。ガラス以外の全物体で実測。
    hits = []
    for s in cab + car + people:
        if s is rim:
            continue
        pos, _, _, d = s.bvh.ray_cast(eye, ray, road_d/ray.y if road_d else 100.)
        if pos is not None:
            hits.append((d, s.name))
    hits.sort()
    windows = {'Formed windscreen', 'Canopy crown', 'Quarter glazing -1', 'Quarter glazing 1'}
    return {'rim_top_world': list(map(float, top)), 'slope': float(slope),
            'road_from_eye_m': road_d, 'road_world_y_m': (y+road_d if road_d else None),
            'panel_vertical_margin_mm': round(gap*1000,4), 'highest_panel_part': part,
            'crosses_windscreen': any(n=='Formed windscreen' for _,n in hits),
            'blocking_meshes': [n for _,n in hits if n not in windows]}


def unreachable_intervals(controller):
    """鎖骨を含む実際のIKの到達状態を5°おきに調べ、境界を0.005°まで二分。"""
    cache = {}
    def reached(angle, which):
        if angle not in cache:
            cache[angle] = controller.set_angle(angle)
        missing = cache[angle]
        return not (any(missing.values()) if which == '両手' else missing[which])

    results = {}
    grid = list(range(-270,271,5))
    for which in ('両手','L','R'):
        cuts = [-270.]
        for a,b in zip(grid,grid[1:]):
            initial = reached(a,which)
            if reached(b,which) == initial:
                continue
            lo,hi = float(a),float(b)
            while hi-lo > .005:
                mid = (lo+hi)*.5
                if reached(mid,which) == initial:
                    lo = mid
                else:
                    hi = mid
            cuts.append((lo+hi)*.5)
        cuts.append(270.)
        results[which] = [[round(a,3),round(b,3)] for a,b in zip(cuts,cuts[1:])
                          if not reached((a+b)*.5,which)]
    controller.set_angle(0)
    return results


def measure_turns(solver, hub, wheel, people, cab, car):
    from mathutils.bvhtree import BVHTree
    from seated_pose import SteeringPose
    from real_clearance import collisions, radial_envelope, max_surface_gap

    rig = bpy.data.objects['DRIVER:DRIVER']
    suit_obj, glove_obj = (bpy.data.objects[n] for n in ('DRIVER:BODY', 'DRIVER:GLOVES'))
    deps = bpy.context.evaluated_depsgraph_get()
    masks, core = arm_regions(suit_obj, people[0])
    sleeve_mask = masks['前腕'] | masks['上腕']
    neutral_sides = []
    for obj, part in ((suit_obj, people[0]), (glove_obj, people[1])):
        rest_x = np.array([v.co.x for v in obj.data.vertices])
        neutral_sides.append(rest_x[part.indices].mean(axis=1) > 0.)
    static = {
        '風防': [p for p in car+cab if p.name.startswith(('Formed windscreen','Windscreen','Canopy | inner'))],
        'ケージ': [p for p in car+cab if p.name.startswith(('Cage |','Main roll cage','Chassis cross tubes'))],
        '計器盤': instrument_parts(cab),
        '内張り': [p for p in cab if p.name.startswith('Liner |')],
    }
    obstacles = {k: solver.tree(np.concatenate([p.triangles for p in parts]))
                 for k, parts in static.items()}
    fixed_parts = [s for s in cab if s not in wheel]
    harness = [s for s in cab if s.name.startswith('Harness |') and 'anchor' not in s.name.lower()]
    ext_tree = solver.tree(np.concatenate([s.triangles for s in car]))
    cab_tree = solver.tree(np.concatenate([s.triangles for s in fixed_parts]))
    end_ext = np.cumsum([len(s.triangles) for s in car])
    end_cab = np.cumsum([len(s.triangles) for s in fixed_parts])
    wheel_triangles = np.concatenate([w.triangles for w in wheel])
    center = np.array(hub.matrix_world.translation)
    axis = hub.matrix_world.to_quaternion() @ Vector((0,0,1))
    local_to_world = np.asarray(hub.matrix_world)[:3,:3]
    local = (wheel_triangles-center) @ local_to_world
    control = SteeringPose(rig, hub.matrix_world.translation, axis)
    body = people[0]
    core_tree = solver.tree(body.triangles[core])
    core_bvh = BVHTree.FromPolygons(body.points.tolist(),body.indices[core].tolist(),all_triangles=True)
    # Axisymmetric superset of the triangle surfaces. The projection gap is
    # a lower bound on the actual 3D distance at every intermediate angle.
    wheel_envelope = solver.tree(radial_envelope(local))
    core_envelope = solver.tree(radial_envelope((body.triangles[core]-center) @ local_to_world))
    bound = float(np.floor(solver.gap(wheel_envelope,core_envelope)[0]*1.e4)/1.e4)
    solver.pop()
    # The hub is attached to its own column. Apply the same full-turn bound
    # to all other fixed cabin surfaces; their rotation-invariant envelopes
    # conservatively contain the original triangles.
    fixed = np.concatenate([p.triangles for p in fixed_parts if not p.name.startswith('Column |')])
    fixed_envelope = solver.tree(radial_envelope((fixed-center) @ local_to_world))
    fixed_bound = float(np.floor(solver.gap(wheel_envelope,fixed_envelope)[0]*1.e4)/1.e4)
    solver.pop()
    solver.pop()
    obstacles['腿・膝・腹'] = core_tree
    fixed_mask = ~(core | masks['前腕'] | masks['上腕'])
    moving = np.array([any(suit_obj.vertex_groups[w.group].name.startswith(
        ('DRIVER:RIG_Arm_', 'DRIVER:RIG_ForeArm_', 'DRIVER:RIG_Clave_', 'DRIVER:RIG_HAND_')) and w.weight>0
        for w in v.groups) for v in suit_obj.data.vertices])
    rigid_mask = fixed_mask & ~moving[body.indices].any(axis=1)
    head_and_boot = solver.tree(np.concatenate([body.triangles[rigid_mask],*[p.triangles for p in people[2:]]]))
    rows = []
    cache = {}
    required = list(range(-270,271,30))
    intermediate = list(range(-90,91,2))
    for angle in dict.fromkeys(required + intermediate):
        key = angle % 360
        if key not in cache:
            deficit = control.set_angle(angle)
            reachable = not any(deficit.values())
            t = radians(angle)
            rotation = np.array(((np.cos(t), np.sin(t), 0),(-np.sin(t), np.cos(t), 0),(0,0,1)))
            rotated = (local @ rotation) @ local_to_world.T + center
            turning = solver.tree(rotated)
            neutral_body = {'腿・膝・腹': round(solver.gap(turning,core_tree)[0],5),
                            'その他の固定部位': round(solver.gap(turning,head_and_boot)[0],5)}
            row = {'reach_deficit_mm': {k:round(float(v),3) for k,v in deficit.items()},
                   'reachable': reachable, 'wheel': neutral_body, 'arms': None,
                   'arm_exterior_contacts': None, 'wheel_crossings': None, 'opposite_arms_mm': None}
            if reachable:
                suit, glove = (Surface(o,deps) for o in (suit_obj,glove_obj))
                region_triangles = {'手袋':glove.triangles,
                                    **{k:suit.triangles[m] for k,m in masks.items()}}
                row['arms'] = {}
                row['arms_core_crossings'] = {}
                for region,tris in region_triangles.items():
                    tree = solver.tree(tris)
                    row['arms'][region] = {k:round(solver.gap(tree,obstacle)[0],5) for k,obstacle in obstacles.items()}
                    row['wheel'][region] = round(solver.gap(tree,turning)[0],5)
                    hits = []
                    if row['arms'][region]['腿・膝・腹'] <= .00001:
                        bvh = (glove.bvh if region=='手袋' else
                               BVHTree.FromPolygons(suit.points.tolist(),suit.indices[masks[region]].tolist(),all_triangles=True))
                        hits = bvh.overlap(core_bvh)
                    row['arms_core_crossings'][region] = len(hits)
                    solver.pop()
                opposed = []
                hand_sides = []
                for right in (False, True):
                    tris = np.concatenate([suit.triangles[sleeve_mask & (neutral_sides[0] == right)],
                                           glove.triangles[neutral_sides[1] == right]])
                    hand_sides.append(tris)
                    opposed.append(solver.tree(tris))
                row['opposite_arms_mm'] = round(solver.gap(*opposed)[0],5)
                row['opposite_arm_crossings'] = 0
                if row['opposite_arms_mm'] <= .00001:
                    side_bvh = [BVHTree.FromPolygons(t.reshape(-1,3).tolist(),
                                np.arange(len(t)*3).reshape(-1,3).tolist(),all_triangles=True) for t in hand_sides]
                    row['opposite_arm_crossings'] = len(side_bvh[0].overlap(side_bvh[1]))
                solver.pop()
                solver.pop()
                combined = solver.tree(np.concatenate(list(region_triangles.values())))
                for label,tree,targets,ends in [('arm_exterior',ext_tree,car,end_ext),('arm_cockpit',cab_tree,fixed_parts,end_cab)]:
                    mm,_,idx = solver.gap(combined,tree)
                    row[label] = {'mm':round(mm,5), 'part': targets[np.searchsorted(ends,idx,side='right')].name}
                solver.pop()
                # The shoulder yoke deforms with the clavicle. At reachable
                # angles use the live remaining body and the two rigid head meshes.
                upper_body = solver.tree(np.concatenate([suit.triangles[fixed_mask], *[p.triangles for p in people[2:]]]))
                row['wheel']['その他の固定部位'] = round(solver.gap(turning, upper_body)[0],5)
                solver.pop()
                row['arm_exterior_contacts'] = collisions([suit,glove],car)
                row['body_fixed_cockpit_contacts'] = collisions([suit,glove],fixed_parts)
                row['harness_maximum_upper_mm'] = {h.name:max_surface_gap(h,suit)['maximum_upper_mm'] for h in harness}
                # Actual solid intersections, including a closed wheel component
                # entirely inside body geometry, require the transformed meshes.
                rotated_parts = []
                for w in wheel:
                    new_points = ((w.points-center) @ local_to_world @ rotation @ local_to_world.T + center)
                    s = Surface.__new__(Surface)
                    s.name, s.indices, s.points = w.name, w.indices, new_points
                    s.triangles = new_points[w.indices]
                    s.lo, s.hi, s._shells = new_points.min(axis=0), new_points.max(axis=0), None
                    s.bvh = BVHTree.FromPolygons(new_points.tolist(),w.indices.tolist(),all_triangles=True)
                    rotated_parts.append(s)
                row['wheel_crossings'] = collisions([suit,glove,*people[2:]],rotated_parts)
            solver.pop()
            cache[key] = row
            if angle in required:
                print(f"操舵 {angle:+d}° 到達 {reachable} 不足mm {row['reach_deficit_mm']}", flush=True)
        if angle in required:
            rows.append({'degrees':angle, **cache[key]})
    dense = []
    for angle in intermediate:
        r = cache[angle % 360]
        if not r['reachable']:
            dense.append({'degrees':angle,'reachable':False})
            continue
        gaps = {key: min(arm[key] for arm in r['arms'].values()) for key in obstacles}
        dense.append({'degrees':angle,'reachable':True,'arm_gaps_mm':gaps,
                      'arm_exterior':r['arm_exterior'],'arm_cockpit':r['arm_cockpit'],
                      'opposite_arms_mm':r['opposite_arms_mm'], 'opposite_arm_crossings':r['opposite_arm_crossings'], 'arm_exterior_contacts':r['arm_exterior_contacts'],
                      'body_fixed_cockpit_contacts':r['body_fixed_cockpit_contacts'],
                      'harness_maximum_upper_mm':r['harness_maximum_upper_mm'],
                      'wheel_crossings':r['wheel_crossings'],
                      'wheel_gloves_mm':r['wheel']['手袋']})
    intervals = unreachable_intervals(control)
    return {'table': rows, 'fine_table': dense, 'continuous_core_lower_bound_mm': bound, 'continuous_fixed_cockpit_lower_bound_mm': fixed_bound,
            'grip_unreachable_deg': intervals['両手'], 'unreachable_by_hand_deg':intervals}
