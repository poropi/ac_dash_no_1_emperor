"""Rest landmarks in metres and a rotation-only, two-key steering grip."""
import math
from mathutils import Matrix, Quaternion, Vector as V
import bpy
from driver_skeleton import BONES
from driver_geometry import rig

HIP = V((0, 0, .842))
SEAT_DATUM = HIP - V((0, -.035, .120))
SEAT = V((0, .17615, .39899))
HUB = V((0, .235, .655))
RIM = .16170
AXIS = V((0, .91517, -.40307)).normalized()
UP_RIM = V((0, -AXIS.z, AXIS.y))
FINGERS = ('Index', 'Middle', 'Ring', 'Pinkie', 'Thumb')
LANDMARKS = {}


def axis_rotation(degrees):
    return Quaternion((1, 0, 0), math.radians(degrees))


def hand_frame(sign):
    length = V((sign*.13, .095, -.987)).normalized()
    across = V((0, 1, 0))
    across = (across - length * length.dot(across)).normalized()
    dorsal = sign * length.cross(across)
    return length, across, dorsal


def finger_names(side, finger):
    if finger == 'Thumb':
        return [f'DRIVER:HAND_{side}_Thumb{i}' for i in (1, 2, 3)]
    return [f'DRIVER:HAND_{finger}{i}' for i in ((1, 2, 3) if side == 'L' else (4, 5, 6))]


def wrist(sign):
    return V((sign*.326, .024, .888))


def finger_path(sign, digit):
    length, across, dorsal = hand_frame(sign)
    base, span, lengths = [
        (.078, .0275, (.034,.024,.019)),
        (.082, .009, (.036,.026,.020)),
        (.079,-.010, (.034,.024,.019)),
        (.072,-.028, (.027,.020,.016)),
        (.029, .025, (.036,.025,.024))][digit]
    thumb = digit == 4
    p = wrist(sign) + length*base + across*span - dorsal*(.008 if thumb else .001)
    path = [p]
    for j, distance in enumerate(lengths):
        if thumb:
            direction = (length*(.68,.81,.88)[j] + across*(.63,.42,.15)[j]
                         - dorsal*(.39,.42,.46)[j])
        else:
            a = math.radians((5, 16, 29)[j] + 2*digit)
            direction = length*math.cos(a) - dorsal*math.sin(a) + across*(.032 * (1.5-digit))
        path.append(path[-1] + direction.normalized()*distance)
    return path


def skeleton():
    landmarks = LANDMARKS
    def add(stem, head, tail):
        landmarks[rig(stem)] = V(head), V(tail)
    landmarks['DRIVER:DRIVER'] = V((0,0,0)), V((0,0,.10))
    add('Center', SEAT_DATUM, SEAT_DATUM + V((0,.04,0)))
    add('Hips', HIP, (0,0,1.055))
    add('Cest',(0,0,1.055),(0,0,1.402))
    add('Nek',(0,0,1.402),(0,-.049946,1.444921))
    add('Head',(0,-.049946,1.444921),(0,0,1.673))
    for side, s in [('L',-1),('R',1)]:
        shoulder = (s*.176,0,1.345)
        elbow = (s*.257,-.013,1.087)
        hand = wrist(s)
        end = V(elbow).lerp(hand,.95)
        def limb(stem, head, tail):
            add(stem+'_'+side, head, tail)
        limb('Clave',(s*.032,0,1.357),shoulder)
        limb('Shoulder',shoulder,(s*.185,-.025,1.318))
        limb('Arm',shoulder,elbow)
        limb('ForeArm',elbow,end)
        limb('ForeArm_END',end,hand)
        limb('HAND',hand,hand + hand_frame(s)[0]*.080)
        for digit, finger in enumerate(FINGERS):
            path = finger_path(s, digit)
            for i,name in enumerate(finger_names(side,finger)):
                landmarks[name] = path[i], path[i+1]
        hip = (s*.088,0,.842)
        knee = (s*.106,.012,.438)
        ankle = (s*.119,-.016,.100)
        ball = (s*.119,.110,.029)
        limb('Leg',hip,knee)
        limb('Shin',knee,ankle)
        limb('Hill',ankle,ball)
        limb('Foot',ball,(s*.119,.168,.028))
    arm = bpy.data.armatures.new('Emperor driver skeleton')
    obj = bpy.data.objects.new('DRIVER:DRIVER',arm)
    bpy.context.collection.objects.link(obj)
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    bpy.ops.object.mode_set(mode='EDIT')
    for name, parent in BONES:
        bone = arm.edit_bones.new(name)
        bone.head, bone.tail = landmarks[name]
        if parent:
            bone.parent = arm.edit_bones[parent]
    bpy.ops.object.mode_set(mode='OBJECT')
    arm.display_type = 'STICK'
    return obj


def basis(a,b):
    a = a.normalized()
    b = (b-a*b.dot(a)).normalized()
    return Matrix((a,b,a.cross(b))).transposed().to_quaternion()


def joint(start, goal, a, b, pole):
    span = goal-start
    direction = span.normalized()
    assert abs(a-b) < span.length < a+b, (span.length, a, b)
    advance = (a*a-b*b+span.length_squared)/(2*span.length)
    offset = (pole-direction*pole.dot(direction)).normalized()
    return start + direction*advance + offset*math.sqrt(max(0,a*a-advance*advance))


def animate(arm):
    pose = arm.pose.bones
    scene = bpy.context.scene
    scene.frame_start, scene.frame_end = 1,2
    for p in pose:
        p.rotation_mode = 'QUATERNION'
        p.keyframe_insert(data_path='rotation_quaternion',frame=1,group=p.name)
    arm.animation_data.action.name = 'Emperor | A pose and seated grip'
    delta = {}
    def set_world(name, q):
        p = pose[name]
        rest = p.bone.matrix_local.to_quaternion()
        parent = p.parent
        while parent and parent.name not in delta:
            parent = parent.parent
        parent_q = delta[parent.name] if parent else Quaternion()
        p.rotation_quaternion = rest.inverted() @ parent_q.inverted() @ q @ rest
        delta[name] = q
        bpy.context.view_layer.update()

    def bone_length(name):
        a,b = LANDMARKS[name]
        return (b-a).length
    def aim(name, direction, twist=None):
        a,b = LANDMARKS[name]
        q = (b-a).rotation_difference(direction)
        if twist:
            q = basis(direction,twist[1]) @ basis(b-a,twist[0]).inverted()
        set_world(name,q)
    # The seat marker is on the bottom of the occupied pelvis. Its offset
    # from the anatomical hip joint remains present in both frames.
    hip_car = SEAT + HIP - SEAT_DATUM
    shoulder_car = V((0,-.239,.683))
    waist = joint(hip_car,shoulder_car,.213,.290,V((0,-1,0)))
    def recline(vector):
        return axis_rotation(math.degrees(math.atan2(-vector.y,vector.z)))
    set_world(rig('Hips'),recline(waist-hip_car))
    set_world(rig('Cest'),recline(shoulder_car-waist))
    set_world(rig('Nek'),axis_rotation(70))
    set_world(rig('Head'),axis_rotation(-3))
    for side,s in [('L',-1),('R',1)]:
        def name(stem):
            return rig(stem+'_'+side)
        def seated_head(stem):
            return pose[name(stem)].head + SEAT - SEAT_DATUM
        # Wrist stays behind the tube, with the metacarpal heads on its outer face.
        grip = HUB+V((s*RIM,0,0))
        outer = V((s,0,0))
        rest_l,rest_w,rest_d = hand_frame(s)
        orientation = basis(AXIS,UP_RIM) @ basis(rest_l,rest_w).inverted()
        hand = grip - AXIS*.077 + outer*.027
        shoulder = seated_head('Arm')
        elbow = joint(shoulder,hand,bone_length(name('Arm')),
                      (wrist(s)-LANDMARKS[name('ForeArm')][0]).length,V((s*.30,-.18,-.95)))
        aim(name('Arm'),elbow-shoulder,(V((0,1,0)),V((0,.7,.7))))
        aim(name('ForeArm'),hand-elbow,(rest_w,UP_RIM))
        set_world(name('HAND'),orientation)
        for digit,finger in enumerate(FINGERS):
            names = finger_names(side,finger)
            # Phalanx directions measured against the actual upholstered rim.
            # Angles are in the rim cross-section, from the steering axis toward
            # the hub. The opposed thumb also travels along the rim tangent.
            curl = {
                'Index':  (39.49, 103.63, 162.93),
                'Middle': (41.57, 100.02, 171.47),
                'Ring':   (37.55, 93.80, 159.73),
                'Pinkie': (30.12, 73.07, 132.00),
                'Thumb':  (69.62, 44.17, -5.32),
            }[finger]
            splay = {'Thumb': (30.96, -4.33, -24.73), 'Index': (2, 0, 0)}.get(finger, (0, 0, 0))
            for n, bend, spread in zip(names, curl, splay):
                bend, spread = math.radians(bend), math.radians(spread)
                cross_section = AXIS * math.cos(bend) - outer * math.sin(bend)
                direction = cross_section * math.cos(spread) + UP_RIM * math.sin(spread)
                aim(n, direction, (rest_w, UP_RIM))
        pedal = V((s*.098,1.032 if s<0 else 1.045,.481 if s<0 else .489))
        toe_out = 17 if side == 'L' else 14.5
        foot_rotation = Quaternion((0,0,1),math.radians(-s*toe_out)) @ axis_rotation(9)
        # The front edge of the sole presses on the inclined pedal.
        contact = V((s*.122,.1761,.003))
        # Offset along the plate normal until the toe just clears the
        # perforated plate and its raised traction ribs.
        pedal_normal = V((0,-1,.41)).normalized()
        sole_offset = .00262 if side == 'L' else .00191
        ankle = pedal + pedal_normal*sole_offset - foot_rotation @ (contact-LANDMARKS[name('Hill')][0])
        hip = seated_head('Leg')
        splay = math.radians(60 if side == 'L' else 58)
        knee = joint(hip,ankle,bone_length(name('Leg')),bone_length(name('Shin')),
                     V((s*math.sin(splay),0,math.cos(splay))))
        thigh_axis = knee-hip
        thigh_roll = Quaternion(thigh_axis, math.radians(s*(20 if side == 'L' else 35)))
        aim(name('Leg'),thigh_axis,(V((1,0,0)),thigh_roll @ V((1,0,0))))
        shin_axis = ankle-knee
        shin_roll = Quaternion(shin_axis, math.radians(s*45))
        aim(name('Shin'),shin_axis,(V((1,0,0)),shin_roll @ V((1,0,0))))
        set_world(name('Hill'),foot_rotation)
        set_world(name('Foot'),foot_rotation)
    for p in pose:
        p.keyframe_insert(data_path='rotation_quaternion',frame=2,group=p.name)
    scene.frame_set(1)
