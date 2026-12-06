"""Design posture for the 1.70 m helmeted driver. World coordinates, in metres."""
from mathutils import Vector as V


def seat_profile(y, z):
    # Keep the slide hardware on the pan. Lower the pelvic pad, increasing the
    # drop towards the crown so the shoulder slots and headrest follow the rake.
    height = z - min(.008, max(0., (z - .379) * .34)) - .177 * max(0., z - .371)
    forward = .027 * max(0., min(1., (.720 - z) / .16))
    # Bring the upper pad ahead of the rear closure, behind the helmet.
    forward += .018 * max(0., min(1., (z - .825) / .040))
    return y + forward, height


H_POINT = (0., *seat_profile(.14915, .41473))
HEAD = V((0., -.267, .814))
HELMET_RADIUS = .150
EYE = HEAD + V((0., .086, .028))
SHOULDER = V((.176, -.239, .683))


def leg_shells():
    """Three pedal positions; the right leg operates brake and throttle in turn.

    These closed diagnostic shells exist only in memory after saving the asset.
    Elliptical thigh/shin sections include clothing; the boot has a flat sole.
    """
    from math import cos, sin, tau
    import bpy
    from clearance import Surface
    from controls import PEDAL_FACES

    def surface(name, rings):
        n = len(rings[0])
        faces = [(i*n+j, i*n+(j+1)%n, (i+1)*n+(j+1)%n, (i+1)*n+j)
                 for i in range(len(rings)-1) for j in range(n)]
        faces += [tuple(reversed(range(n))), tuple(range(n*(len(rings)-1), n*len(rings)))]
        mesh = bpy.data.meshes.new(name)
        mesh.from_pydata([v for row in rings for v in row], [], faces)
        obj = bpy.data.objects.new(name, mesh)
        bpy.context.scene.collection.objects.link(obj)
        try:
            return Surface(obj, bpy.context.evaluated_depsgraph_get())
        finally:
            bpy.data.objects.remove(obj, do_unlink=True)
            bpy.data.meshes.remove(mesh)

    shells = []
    for pedal, (x, y, z), _, _ in PEDAL_FACES:
        sign = -1 if pedal == 'Clutch' else 1
        # Slices are at the hip, thigh, knee, calf and ankle.
        stations = [(sign*.080,H_POINT[1],.450,.055,.046),
                    (sign*.086,.332,.511,.061,.056),
                    (sign*.089,.545,.586,.053,.053),
                    (sign*.082+x*.12,.670,.557,.051,.049),
                    (sign*.037+x*.58,.802,.513,.044,.043),
                    (x,y-.142,.477,.034,.031)]
        rings = [[(cx+rx*cos(tau*k/32), cy, cz+rz*sin(tau*k/32)) for k in range(32)]
                 for cx,cy,cz,rx,rz in stations]
        shells.append(surface(pedal+' leg', rings))
        # Profile from the heel through the sole to the pedal and back along
        # the vamp. The front of the boot meets the inclined face at z.
        profile = [(y-.225,.430),(y-.220,.420),(y-.186,.420),(y-.126,.431),
                   (y-.055,z-.034),(y-.018,z-.024),(y,z),(y+.0139,z+.034),
                   (y+.010,z+.044),(y-.005,z+.054),(y-.048,z+.063),
                   (y-.142,.530),(y-.194,.511),(y-.222,.486)]
        sections = [(-.046,.81),(-.039,.98),(-.026,1),(.026,1),(.039,.98),(.046,.81)]
        rings = [[(x+dx, (py-y+.106)*scale+y-.106, (pz-.477)*scale+.477)
                  for py,pz in profile] for dx,scale in sections]
        shells.append(surface(pedal+' boot', rings))
    return shells


def fit_report(cabin, car):
    from math import acos, degrees
    import bpy
    from clearance import distance_worker, inspect_intersections
    from controls import PEDAL_FACES
    from handoff import triplet

    objects = bpy.data.objects
    hip = objects['SEAT_H_POINT'].matrix_world.translation
    eye = objects['DRIVER_EYE'].matrix_world.translation
    wheel = objects['STEER_HR']
    hub = wheel.matrix_world.translation
    assert (eye - HEAD).length < HELMET_RADIUS
    rows = []
    def head_gap(label, surfaces, minimum):
        d, name = min((s.bvh.find_nearest(HEAD)[3]-HELMET_RADIUS, s.name) for s in surfaces)
        assert d >= minimum, f'ヘルメット × {name}: {d*1000:.2f} mm'
        escaped = name.replace('|', r'\|')
        rows.append(f'| {label} | {d*1000:.1f} | `{escaped}` |')

    head_gap('屋根・風防', [s for s in car if s.name.startswith(('Canopy crown','Engine cowl','Formed windscreen'))], .020)
    head_gap('吸気管・蛇腹・吸気口', [s for s in car if 'intake' in s.name.lower()], .020)
    head_gap('ロールケージ・横桟', [s for s in car+cabin if s.name.startswith(('Main roll cage','Chassis cross tubes','Cage |'))], .020)
    head_gap('ヘッドレスト表皮', [s for s in cabin if s.name == 'Bucket | headrest cushion'], 0.)
    head_gap('運転席・外装の全メッシュ', cabin + car, 0.)
    heads = '\n'.join(rows)

    feet = leg_shells()
    assert max(max(abs(s.lo[0]),abs(s.hi[0])) for s in feet) <= .150
    inspect_intersections(feet, car)
    fixed = [s for s in cabin if s.name.startswith(('Handwheel','Column','Fascia','Footwell','Pedal box','Cage |','Liner |'))]
    inspect_intersections(feet, fixed)
    for part in feet:
        pedal = part.name.split()[0]
        other_controls = [s for s in cabin if s.name.split(' |')[0] in ('Clutch','Brake','Throttle')
                          and (not part.name.endswith(' boot') or not s.name.startswith(pedal+' |'))]
        inspect_intersections([part], other_controls)

    groups = [
        ('前アーム・ピボット',('Wishbone','BallPin','PivotClevis','PivotFasteners')),
        ('ダンパー・ばね・支持金具',('Shock','Damper','CoilWire','PistonRod','UpperShock','LowerShock','UpperMountClevis','AdjusterAndUpperSeat','LowerSpringSeat')),
        ('タイロッド・継手',('ToeRod','LinkBearings')),
        ('ノーズ裏面',('Bonnet','Nose chin')),
        ('前デフのケース',('Front drive casing',)),
    ]
    nearby = [[s for s in car if not s.name.endswith(('_LR','_RR')) and s.name.startswith(prefix)]
              for _,prefix in groups]
    box = [s for s in cabin if s.name.startswith(('Footwell','Clutch','Brake','Throttle','Pedal box'))]
    foot_distances = distance_worker(feet, car, nearby)
    box_distances = distance_worker(box, car, nearby)
    rows = []
    for (label,_),(d,i,j),(box_d,_,_) in zip(groups,foot_distances,box_distances):
        assert min(d,box_d) > 0
        rows.append(f'| {label} | {d*1000:.1f} | {box_d*1000:.1f} | `{feet[i].name}` ／ `{car[j].name}` |')
    legs = '\n'.join(rows)

    # Sight rays through the open rear cross-section must terminate on cabin geometry.
    for ix in range(-20, 21):
        x = ix * .0156
        roof = .764 - .090 * abs(x) / .319
        for iz in range(25):
            z = .364 + (roof-.364)*iz/24
            ray = (V((x, .478, z))-eye).normalized()
            assert any(s.bvh.ray_cast(eye,ray,2.)[3] is not None for s in cabin), (x,z)

    shoulder_gap = (hub-SHOULDER).length
    assert .45 <= shoulder_gap <= .55
    grip = wheel.matrix_world @ V((.161*3**.5/2,-.161/2,0))
    reach = (grip-SHOULDER).length
    upper, lower = .280, .290  # shoulder–elbow and elbow–palm centre
    elbow = degrees(acos((upper**2+lower**2-reach**2)/(2*upper*lower)))
    pedal_rows = []
    for name, point, _, _ in PEDAL_FACES:
        plate = next(s for s in cabin if s.name == name+' | perforated pedal')
        assert plate.bvh.find_nearest(point)[3] < 1e-5
        d = (V(point)-hip).length
        assert .85 <= d <= .95
        pedal_rows.append(f'| {name} | {triplet(point)} | {d:.3f} |')
    return f"""## 依頼 03　身長1.70 mの運転手に合わせた変更

座面の谷を旧位置から前へ27 mm、下へ16 mm移した。背もたれは肩に向かうほど低くした。座面の谷から肩ベルト穴の下縁まで、シェル中央の2点を結ぶと鉛直から後方へ61.2°傾く。ヘッドレストの上部を前へ18 mm、後方の隔壁を後ろへ20 mm移した。肩ベルトの穴・帯・バックルは座席に合わせて移した。ハブは前へ17 mm、下へ10 mm移し、計器とスイッチの左右の順序を保った。

| 取付点 | ワールド座標 (X, Y, Z) m |
|---|---|
| 腰 `SEAT_H_POINT` | {triplet(hip)} |
| 両眼中央 `DRIVER_EYE` | {triplet(eye)} |
| ハンドル中心 `STEER_HR` | {triplet(hub)} |
| ハンドルの軸（ローカル +Z の単位ベクトル） | {triplet(wheel.matrix_world.to_quaternion() @ V((0,0,1)))} |
| ヘルメット球の中心 | {triplet(HEAD)} |
| 肩関節（本人の右。左は X の符号が反対） | {triplet(SHOULDER)} |

左右それぞれの肩からハブまでは **{shoulder_gap:.3f} m**。10時・2時の握り位置で肩から掌の中心まで {reach:.3f} m。上腕280 mm、肘から掌の中心まで290 mmの設計寸法では肘の内角が {elbow:.0f}° になる。右肩からシフトノブ中心までは {(V((.253,.200,.664))-SHOULDER).length:.3f} m。

### ヘルメットと視界

球の半径は150 mm。球中心から各部の評価済み三角形までの最短距離から半径を引いた。目は球の中心より前へ86 mm、上へ28 mmの位置にある。前方視界の実測は下の「目の高さと前方視界」にまとめた。

| 相手 | 球表面との最短距離 (mm) | 最も近い部品 |
|---|---:|---|
{heads}

### ペダルと脚の通り道

3枚の踏み面を前へ移し、前デフをまたぐ高さまで床を56 mm持ち上げた。左右の壁、上板、前端の隔壁が足元を囲う。前端の内幅は297 mm。目から足元の入口に向けて41列×25行の視線を飛ばすと、1,025本すべてが運転席の面に当たった。距離は腰から踏み面中央への直線長。

| ペダル | 踏み面中央 (X, Y, Z) m | 腰から (m) |
|---|---|---:|
{chr(10).join(pedal_rows)}

左足でクラッチ、右足でブレーキまたはアクセルを踏む3位置を検査した。検査用の脚は、厚みを持つ太腿・膝・すね・靴の閉じた断面で近似した。膝は (±0.089, 0.545, 0.586) m、足首は各踏み面から142 mm後方。靴幅は92 mmで、脚と靴の外端は車体中心から左右147 mm以内に入る。床・壁・操舵部・外装との面交差および閉じた相手への完全内包は0組。対応する踏み面には靴底の先が触れる。

| 外装の相手 | 脚・靴から (mm) | 床・壁・ペダルから (mm) | 脚側の最短の組 |
|---|---:|---:|---|
{legs}

値は外装を静止位置に置いたBlenderでの測定。1.70 mはヘルメット込みの設計身長で、次工程の人物を上記の腰・肩・頭と踏み面に合わせる。ゲームの運転手アニメーションでの動的なすき間は未検証。 依頼03の納品時点では、ゲーム向けの `tools/driver_seat.py`（腰・目・ハブ）と `tools/physics.py`（運転席視点）が依頼02の座標を使っている。ゲームに組み込む際は新しい取付点を使う。"""
