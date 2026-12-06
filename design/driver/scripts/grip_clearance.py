"""運転席の静止把持。車輪の局所軸まわりに手首・指節だけを補正する。"""
from math import radians
from mathutils import Matrix, Quaternion, Vector
import bpy


def turn_grip_bone(rig, bone, axis, angles, right):
    # X points right, Z is the steering axis; the reflected right hand
    # has the opposite sign for rotations about Y and Z.
    x = Vector((1,0,0))
    z = axis.normalized()
    y = z.cross(x).normalized()
    local = Matrix((x,y,z)).transposed().to_quaternion()
    a,b,c = (radians(v) for v in angles)
    sign = -1 if right else 1
    delta = Quaternion(x,a) @ Quaternion((0,1,0),sign*b) @ Quaternion((0,0,1),sign*c)
    world_delta = local @ delta @ local.inverted()
    # A world-space change of the bone frame, expressed as a local basis correction.
    pose = rig.pose.bones[bone]
    frame = (rig.matrix_world @ pose.matrix).to_quaternion()
    pose.rotation_quaternion = pose.rotation_quaternion @ frame.inverted() @ world_delta @ frame
    bpy.context.view_layer.update()


def adjust_grip(rig, hub, axis):
    """25°の把持角を維持し、カラー・スポークが通る指先の側に余裕を作る。"""
    for side in ('L', 'R'):
        right = side == 'R'
        turn_grip_bone(rig, 'DRIVER:RIG_HAND_'+side, axis, (0,-1,0), right)
        for finger, joint, angles in (
                ('Index',2,(1,-25.5,9)),
                ('Index',1,(0,-.5,1)),
                ('Middle',2,(4.5,-18,-1.5)),
                ('Middle',1,(-1,.75,-1)),
                ('Ring',2,(4.5,-12.5,-2)),
                ('Ring',1,(1,.625,-.5)),
                ('Pinkie',1,(-16.274, -21.714, 19.736)),
                ('Thumb',1,(16.467, 0.924, -19.302))):
            if finger == 'Thumb':
                name = f'DRIVER:HAND_{side}_Thumb{joint}'
            else:
                name = f'DRIVER:HAND_{finger}{joint + (3 if right else 0)}'
            turn_grip_bone(rig, name, axis, angles, right)
