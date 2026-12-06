"""運転席の取付点（kn5 座標）の唯一の定義。driver_pose.py・driver_steer.py・driver.py・physics.py・validate.py はここから読む。

値は運転席の作者の design/cockpit/report.md「依頼 04b」の表の案 A（本体の design/cockpit/dash_emperor_cockpit.blend。
Blender 座標: +Y が前・+X が右・+Z が上）を kn5 = (−bx, bz, by) に直したもの。案 B（variants/close_reach）は使わない。
運転席の .blend が変わったら、ここだけを直す。tests/test_exterior_export.py が、組み立てた主 kn5 の空（DRIVER_EYE・SEAT_H_POINT・STEER_HR）と
ここの値の一致を確かめる（ずれたらテストが落ちる）。
"""


def kn5(bx, by, bz):
    """Blender の (bx, by, bz) を kn5 (x 左・y 上・z 前) に。"""
    return (-bx + 0.0, bz, by)


SEAT_H_POINT = kn5(0.0, 0.026296, 0.559906)     # 座面と背もたれの交わる所（座面のしわ）
# 両眼の中央。作者の表は 6 桁で 1.218085。5 桁に丸める car.ini の DRIVEREYES が丸めの境目に来ないよう、
# design/driver/renders/fit_measurements.json の markers の 7 桁の値を使う。
DRIVER_EYE = kn5(0.0, -0.039407, 1.2180845)
STEER_HUB = kn5(0.0, 0.3851, 0.9744)            # STEER_HR（ハンドル中心）
STEER_AXIS = kn5(0.0, 0.996917, -0.078459)      # STEER_HR のローカル Z（コラムの奥向き、下へ 4.5°）。kn5_axes で向け直した後の世界の向き

# 運転手の置き場: 運転席の作者の空 DRIVER_HIP（「リグは DRIVER_HIP に RIG_Center を合わせる」）。DRIVER_HIP_BONE の原点をここに置く。
# このモデルの DRIVER:RIG_Center は骨盤の関節ではなく「着座用の骨盤基準」で、股関節の中点（DRIVER:RIG_Hips の原点）の 35 mm 前・120 mm 下。
# 04b（案 A）では股関節の中点は (0, 0.170, 0.5755)（Blender）に来る。座面のしわ SEAT_H_POINT はここより 104 mm 上
# （03c では 25 mm 下だった。置く骨の意味は 03c と同じで、座面との位置関係だけが変わった）。
DRIVER_HIP = kn5(0.0, 0.205, 0.4555)
DRIVER_HIP_BONE = "DRIVER:RIG_Center"
# 運転手の左右の肩の関節（RIG_Arm_L / R の原点）の中点。上体の曲げはこの点に肩を合わせて決める（tools/driver_pose.py）。
# 04b（案 A）の着座（design/driver/scripts/fit_render.py の setup = seated_pose.py の pose_character を本体の運転席に置いて測った値。
# 左右の肩は (±0.176, −0.0815001, 1.0111107)）。
DRIVER_SHOULDER = kn5(0.0, -0.0815001, 1.0111107)
# モデルの目: ヘルメット（DRIVER:HELMET の外接箱の中心）から目へのずれ（頭の骨のローカル = kn5 の向き、y 上・z 前）。
# seated_pose.py の目（立ち姿の Blender (0, 0.080, 1.574) を頭の骨で動かした点）とヘルメットの中心の差。04b（案 A）の着座で測り直すと、
# 着座の目 (0, −0.039407, 1.218084) − ヘルメットの中心 (0, −0.109907, 1.213085) で、03c の値（立ち姿のヘルメットの中心 (0, 0.0095, 1.569) との差）と同じ。
EYE_IN_HELMET = (0.0, 0.005, 0.0705)
# ハンドルのリム（04b の design/driver/renders/fit_measurements.json の wheel: STEER_HR の子メッシュから測った 9 時・3 時の断面中心
# (±0.1617, 0.3851, 0.9744)、断面の幅 27.0 mm・軸方向の厚さ 30.4 mm）。管の半径は断面の幅・厚さの半分の平均（13.5 と 15.2 mm の平均）。
RIM_RADIUS = 0.1617                             # 管の中心の円の半径
RIM_TUBE_RADIUS = 0.0144                        # 管の半径
# 脚の関節: 運転席の作者の着座（design/driver/renders/fit_measurements.json の bone_heads_world。04b 案 A の本体で、
# 承認した座り方）の、膝（RIG_Shin の原点）・足首（RIG_Hill の原点）・母指球（RIG_Foot の原点）。tools/driver_pose.py は脚をここへ解く。
# 作者の着座では靴底の先が踏み面に触れる（報告の「Clutch / Throttle の靴底と踏み面」0.00091・0.00099 mm）。
# 2026-11-29 まで（f4929e8 まで）は靴の爪先（いちばん前の点）を踏み面の中央に置いて解いていて、膝が作者より 61〜62 mm 高く 42 mm 後ろ、
# 足首・母指球が 67〜72 mm 後ろだった（腿が手に近く、下がる手を離す角度 GRIP_DOWN_DEG を 30° に狭めた原因）。
DRIVER_KNEE = {"L": kn5(-0.067423, 0.5224549, 0.7730762), "R": kn5(0.0709206, 0.5202543, 0.7772778)}
DRIVER_ANKLE = {"L": kn5(-0.0489267, 0.8392692, 0.6527278), "R": kn5(0.0553949, 0.8386442, 0.6607279)}
DRIVER_BALL = {"L": kn5(-0.0885593, 0.9689017, 0.6023127), "R": kn5(0.0893353, 0.9698821, 0.6103128)}
# ペダルの踏み面の中央。左足でクラッチ、右足でアクセル。
PEDAL_CLUTCH = kn5(-0.086998, 0.963795, 0.572104)
PEDAL_BRAKE = kn5(0.0, 0.974, 0.557)
PEDAL_THROTTLE = kn5(0.087998, 0.964712, 0.580105)

# 下がる側の手がリムを握っていられる、中立から片側の角度（度）。steer.ksanim（tools/driver_steer.py）は、右へ切ると右手・左へ切ると左手が
# この角度（中立の 3 時・9 時から下へ）まで握って回り、その先はリムに載せたまま手の中でハンドルを滑らせ、ころあいで上の方を握り直す（持ち替え）。
# 上がる側の手の限界は腕の届く範囲で決まる（driver_steer.grip_arcs）。手はこの角度の外へは下がらない。
# 値: 腕（上腕・前腕・手袋）と腿・膝・腹のすき間 10 mm（design/cockpit/report.md「依頼 04b」の案 A の合格の考え方「腕・手袋と腿・膝・腹」）を、
# この運転手の座った姿勢（tools/driver_pose.py。脚は作者の着座の関節 DRIVER_KNEE・DRIVER_ANKLE・DRIVER_BALL へ解く）で 1° ごとに測った
# （tools/driver_clearance.py。右手 50°: 12.6 mm、51°: 10.1 mm、52°: 7.0 mm。左手 50°: 16.3 mm、52°: 11.3 mm）。51° は余裕が 0.1 mm しか
# 無いので 50° にした。04b の承認値は 40°（作者の Blender での測り方で 10.74 mm）。
# 履歴: 40（HAND_FOLLOW_DEG。手がハンドルと一緒に回る角度、その外は止めてハンドルだけ回した）→ 30（f4929e8。脚を爪先で解いていて膝が
# 作者より 61〜62 mm 高く、32° で 8.6 mm だった）→ 50（脚を作者の着座へ解いた）。
# 車のハンドルが回る角度（tools/physics.py の PHYS["steer_lock_wheel"] = 270、car.ini の STEER_LOCK、driver3d.ini の LOCK）とは別の値。
GRIP_DOWN_DEG = 50.0
# ハンドルのスポーク（Handwheel | drilled spider）の根元の、ハンドルに対する時計の位置（度。運転手から見て 12 時から時計回り、ハンドル 0° のとき）。
# 組み立てた主 kn5 の STEER_HR の下のメッシュを、リムの近く（半径 0.14〜0.16 m）で測った（3 時 80〜100°、6 時 170〜190°、9 時 260〜280°）。
# 握り直した手がスポークを握り込まないように使う（tools/driver_steer.py の SPOKE_CLEAR_DEG）。
STEER_SPOKE_CLOCK_DEG = (90.0, 180.0, 270.0)


def driver_cockpit():
    """運転手の座らせ方（driver_pose・driver_steer）が使う取付点の辞書（kn5 座標、list）。"""
    return {"hip": list(DRIVER_HIP), "shoulder": list(DRIVER_SHOULDER), "eye": list(DRIVER_EYE), "wheel_center": list(STEER_HUB), "wheel_axis": list(STEER_AXIS),
            "rim_radius": RIM_RADIUS, "rim_tube_radius": RIM_TUBE_RADIUS,
            "pedal_left": list(PEDAL_CLUTCH), "pedal_right": list(PEDAL_THROTTLE),
            "knee_left": list(DRIVER_KNEE["L"]), "knee_right": list(DRIVER_KNEE["R"]),
            "ankle_left": list(DRIVER_ANKLE["L"]), "ankle_right": list(DRIVER_ANKLE["R"]),
            "ball_left": list(DRIVER_BALL["L"]), "ball_right": list(DRIVER_BALL["R"])}
