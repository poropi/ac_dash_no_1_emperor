"""04b。1.70 m のリグを、左右の手首・足首を基準に着座させる。"""
import math

import bpy
from mathutils import Quaternion, Vector

HIP = Vector((0., .170, .5755))
RIG_CENTER = HIP + Vector((0., .035, -.120))
RIG = "DRIVER:DRIVER"
MESHES = ("DRIVER:BODY", "DRIVER:GLOVES", "DRIVER:HELMET", "DRIVER:VISOR")
RIM_RADIUS = .1617
SIDES = (("L", -1), ("R", 1))


def xrot(angle):
    return Quaternion((1, 0, 0), math.radians(angle))


class Joints:
    def __init__(self, rig):
        self.rig = rig
        self.update = bpy.context.view_layer.update

    def bone(self, name):
        return self.rig.pose.bones["DRIVER:RIG_" + name]

    def point(self, name):
        return self.rig.matrix_world @ self.bone(name).head

    def rotation(self, name):
        p = self.bone(name)
        return p.matrix.to_quaternion() @ p.bone.matrix_local.to_quaternion().inverted()

    def turn(self, name, target):
        p = self.bone(name)
        parent = p.parent
        inheritance = parent.matrix.to_quaternion() @ parent.bone.matrix_local.to_quaternion().inverted()
        rest = p.bone.matrix_local.to_quaternion()
        p.rotation_quaternion = rest.inverted() @ inheritance.inverted() @ target @ rest
        self.update()

    def solve(self, upper, lower, end, goal, pole, twist):
        shoulder, joint0, wrist = [self.point(name) for name in (upper, lower, end)]
        a, b = (joint0 - shoulder).length, (wrist - joint0).length
        span = goal - shoulder
        d = span.length
        if d < abs(a - b) or d > a + b:
            raise ValueError(f"{upper} の手首または足首まで {d:.5f} m、骨長 {a+b:.5f} m")
        u = span.normalized()
        along = (d*d + a*a - b*b) / (2*d)
        bend = (pole - u*pole.dot(u)).normalized()
        joint = shoulder + along*u + math.sqrt(max(0., a*a - along*along))*bend
        self.turn(upper, (joint0 - shoulder).rotation_difference(joint - shoulder) @ self.rotation(upper))
        joint, wrist = self.point(lower), self.point(end)
        self.turn(lower, (wrist - joint).rotation_difference(goal - joint) @ self.rotation(lower))
        self.turn(end, twist)


def elbow_pole(sign):
    return Vector((sign*.35, -.18, -1.))


def pose_character(rig, hub, axis, pedal_faces, center=RIG_CENTER):
    """フレーム2の手指・靴の向きを継承する。リグとデータは着座確認用のコピー。"""
    basis = {p.name: p.matrix_basis.copy() for p in rig.pose.bones}
    rig.animation_data_clear()
    for p in rig.pose.bones:
        p.matrix_basis = basis[p.name]
    joints = Joints(rig)
    joints.update()
    original = {s: (joints.point("HAND_"+s), joints.rotation("HAND_"+s), joints.rotation("Hill_"+s))
                for s, _ in SIDES}
    base = joints.point("Center")
    # 03b のフレーム2が記憶している、ハブに対する手首の相対姿勢。
    old_hub = Vector((0, .235, .655))
    old_center = Vector((0, .17615, .39899))
    old_axis = Vector((0, .915, -.403)).normalized()
    adjust = old_axis.rotation_difference(axis)
    rig.location += center - base
    joints.update()
    for name, inclination in (("Hips", 30), ("Cest", 30), ("Nek", 15), ("Head", 0)):
        joints.turn(name, xrot(inclination))

    for (side, sign), pedal in zip(SIDES, (pedal_faces[0], pedal_faces[2])):
        hand, hand_rotation, ankle_rotation = original[side]
        grip = Vector((sign*RIM_RADIUS, 0, 0))
        tangent = Vector((0, -axis.z, axis.y))
        wrap = Quaternion(tangent, math.radians(sign*25))
        goal = hub + grip + wrap @ (adjust @ (hand - base + old_center - old_hub) - grip)
        joints.solve("Arm_"+side, "ForeArm_"+side, "HAND_"+side, goal, elbow_pole(sign),
                     wrap @ adjust @ hand_rotation)
        sole = Vector((sign*.119, .100, 0))
        # 接線上の三角形が丸め誤差で裏へ抜けないように、踏面法線に沿って 1 µm 離す。
        heel = joints.bone("Hill_"+side).bone.head_local
        foot_goal = Vector(pedal[1]) + ankle_rotation @ (heel - sole + Vector((0, 0, .000001)))
        joints.solve("Leg_"+side, "Shin_"+side, "Hill_"+side, foot_goal, Vector((0, 0, 1)), ankle_rotation)

    from grip_clearance import adjust_grip
    adjust_grip(rig, hub, axis)
    head = joints.bone("Head")
    return rig.matrix_world @ head.matrix @ head.bone.matrix_local.inverted() @ Vector((0, .080, 1.574))


class SteeringPose:
    """左右の把持点と手の向きをハブに固定し、肩から手首までの二節を角度ごとに解く。"""

    def __init__(self, rig, hub, axis):
        self.joints = joints = Joints(rig)
        self.hub, self.axis = hub.copy(), axis.normalized()
        self.neutral = {}
        self.clavicles = {}
        self.arms = {}
        for side, _ in SIDES:
            names = tuple(stem + side for stem in ("Arm_", "ForeArm_", "HAND_"))
            shoulder, elbow, wrist = [joints.point(n) for n in names]
            self.arms[side] = (names, shoulder, wrist, joints.rotation(names[2]),
                               (elbow-shoulder).length, (wrist-elbow).length)
            clavicle = "Clave_" + side
            self.clavicles[side] = joints.rotation(clavicle)
            self.neutral.update({n: joints.bone(n).matrix_basis.copy() for n in (*names, clavicle)})

    def set_angle(self, degrees):
        """絶対舵角。到達不能なら両腕を中立に戻し、左右の不足分 (mm) を返す。"""
        joints = self.joints
        for name, matrix in self.neutral.items():
            joints.bone(name).matrix_basis = matrix
        joints.update()
        rotation = Quaternion(self.axis, math.radians(degrees))
        goals, shortage = {}, {}
        # 中立から手が対側へ近づくにつれて肩甲帯を前へ出す。
        # 鎖骨の骨長を保った回旋で、上腕が腹部へ巻き込むのを防ぐ。
        travel = min(1., 1 - math.cos(math.radians(degrees)))
        for side, sign in SIDES:
            clavicle = "Clave_" + side
            advance = Quaternion((0, 0, 1), sign*math.radians(23)*travel)
            lift = Quaternion((0, 1, 0), -sign*math.radians(10)*travel)
            joints.turn(clavicle, advance @ lift @ self.clavicles[side])
            names, _, wrist, _, a, b = self.arms[side]
            shoulder = joints.point(names[0])
            goals[side] = self.hub + rotation @ (wrist - self.hub)
            span = (goals[side] - shoulder).length
            shortage[side] = 1000*max(0., span - (a+b), abs(a-b) - span)
        if any(shortage.values()):
            for name, matrix in self.neutral.items():
                joints.bone(name).matrix_basis = matrix
            joints.update()
        elif degrees:
            for side, sign in SIDES:
                names, _, _, twist, _, _ = self.arms[side]
                direction = (goals[side] - joints.point(names[0])).normalized()
                # 肩と手首を結ぶ線から、外へ、かつ下へ肘を離す。
                # 線に垂直な平面で外下ベクトルの Y 成分を求める。
                outward, down = sign, -.12
                side_pole = Vector((outward, -(outward*direction.x + down*direction.z)/direction.y, down))
                pole = elbow_pole(sign).lerp(side_pole, travel)
                joints.solve(*names, goals[side], pole, rotation @ twist)
        return shortage
