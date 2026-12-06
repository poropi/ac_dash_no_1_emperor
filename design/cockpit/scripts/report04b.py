"""A・Bそれぞれの保存済み .blend で採寸した JSON から、04b の報告を更新する。"""
import json
from math import acos, degrees, dist
from pathlib import Path

from refit04b_tables import steering_tables, grip_range


DESIGN = Path(__file__).resolve().parents[2]
COCKPIT = DESIGN/'cockpit'
DRIVER = DESIGN/'driver'
B_PATH = COCKPIT/'variants/close_reach'
ANCHOR = '<a id="refit04b"></a>'


def read(path):
    return json.loads(path.read_text())


def triplet(point):
    return '(' + ', '.join(f'{v:.6f}' for v in point) + ')'


def angle(p, q, r):
    a = [x-y for x,y in zip(p,q)]
    b = [x-y for x,y in zip(r,q)]
    return degrees(acos(sum(x*y for x,y in zip(a,b))/(dist(p,q)*dist(q,r))))


def placement(a,b):
    rows = []
    for key in ('SEAT_H_POINT','DRIVER_HIP','DRIVER_EYE','STEER_HR','ARROW_OIL',
                'ARROW_RPM','ARROW_TEMP','ARROW_FUEL'):
        rows.append((key,a['markers'][key],b['markers'][key]))
    rows.append(('STEER_HR ローカル +Z',a['wheel']['axis'],b['wheel']['axis']))
    rows.extend((k+' 踏み面',p,b['pedal_centres'][k]) for k,p in a['pedal_centres'].items())
    return '\n'.join(f'| {k} | {triplet(x)} | {triplet(y)} |' for k,x,y in rows)


def statics(a,b):
    rows = []
    def add(label,require,lookup,precision=3):
        rows.append(f'| {label} | {require} | {lookup(a):.{precision}f} | {lookup(b):.{precision}f} |')
    for label,key,limit in (
        ('計器盤・スイッチ類','dashboard','≥10'),('計器盤裏箱','enclosure','≥10'),
        ('コラム','column','≥10'),('床・踵板と体','floor','交差0'),
        ('足元左壁と体','side_wall_L','交差0'),('足元右壁と体','side_wall_R','交差0'),
        ('足元・ペダルと前デフ','足元と前デフ','≥15'),
        ('足元・ペダルと前足回り','足元と前足まわり','≥15'),('足元・ペダルとノーズ','足元とノーズ','≥15'),
        ('頭と屋根・風防','helmet_roof','≥20'),('頭と吸気管','helmet_intake','≥20'),
        ('頭とケージ','helmet_cage','≥20'),('頭とヘッドレスト','helmet_headrest','≥20'),
        ('運転席と全外装','cockpit_exterior','交差0'),('運転手と全外装','driver_exterior','交差0')):
        add(label,limit,lambda d:d['static_clearance'][key]['mm'])
    for k in ('Clutch','Throttle'):
        add(k+' の靴底と踏み面','接触相当',lambda d:d['sole_pedal_mm'][k],5)
    add('下半身と回転ハンドル','全周 ≥15',lambda d:d['steering']['continuous_core_lower_bound_mm'])
    add('回転ハンドルと固定内装（接続するコラムを除く）','全周で交差0',lambda d:d['steering']['continuous_fixed_cockpit_lower_bound_mm'])
    add('回転ハンドルと全外装','全周で交差0',lambda d:d['swept_wheel_exterior_sphere_mm']['clearance_lower_bound'])
    add('リム上端への視線と計器盤上縁の高低差','>0',lambda d:d['rim_sight']['panel_vertical_margin_mm'])
    add('リム越しの路面までの水平距離（m）','≤20 m',lambda d:d['rim_sight']['road_from_eye_m'])
    return '\n'.join(rows)


def amend(path, text, previous):
    history = path.read_text().split(ANCHOR)[0].rstrip()
    history = history.replace(previous, '1.30倍外装での現行の取付点・着座検査・比較画像は[依頼04b](#refit04b)に掲載。')
    path.write_text(history+'\n\n'+ANCHOR+'\n\n'+text.strip()+'\n')


def summarize_angles(d):
    def valid(r):
        if not r['reachable'] or r['wheel_crossings'] or r['arm_exterior_contacts']:
            return False
        return r['opposite_arms_mm']>0 and all(
            gap >= (10 if target=='腿・膝・腹' else 15)
            for arm in r['arms'].values() for target,gap in arm.items())
    runs = d['steering']['table']
    failed = [str(r['degrees'])+'°' for r in runs if r['reachable'] and not valid(r)]
    intervals = d['steering']['grip_unreachable_deg']
    reach = '、'.join(f'{lo:.1f}°〜{hi:.1f}°' for lo,hi in intervals) if intervals else '該当区間なし'
    return (f'肩から手首までの骨長で両手が届かない区間は {reach}。'
            f'30°刻みのうち、ポーズを作れてもすき間・交差条件を外れる角度は {"、".join(failed) or "なし"}。')


def grip_notes(a,b):
    lines=[]
    for label,d,limit in (('A',a,40),('B',b,90)):
        summary=grip_range(d,limit)
        targets=summary['腕と各対象_mm']
        assert not summary['交差のある舵角'], summary
        assert summary['ベルト浮き上限_mm'][1] <= 10, summary
        assert all(g[1] >= (10 if k=='腿・膝・腹' else 15) for k,g in targets.items()), summary
        lines.append(f"{label}は中立から左右{limit}°で持ち替える案。"
                     f"2°刻み{summary['サンプル数']}姿勢で、腕・手袋と腿・膝・腹は最小"
                     f"{targets['腿・膝・腹'][1]:.2f} mm、風防は{targets['風防'][1]:.2f} mm、"
                     f"ケージは{targets['ケージ'][1]:.2f} mm、計器盤は{targets['計器盤'][1]:.2f} mm、"
                     f"内張りは{targets['内張り'][1]:.2f} mm。左右の腕同士は"
                     f"{summary['反対腕_mm'][1]:.2f} mm以上離れる。"
                     f"この範囲の交差検出は{len(summary['交差のある舵角'])}姿勢、全ベルト・金具の浮き上限は"
                     f"{summary['ベルト浮き上限_mm'][1]:.2f} mm。")
    return '\n\n'.join(lines) + ('\n\nいずれも持ち替え時期の提案。手を離して次の位置を握るまでの軌道は未検証。'
        '±270°の検査では中立の握り位置を保って角度ごとに二節の腕を解き、鎖骨を回して肩を前へ出す。'
        '連続した全角度を保証する値は、回転ハンドルと下半身等の回転包絡面による下限に限る。')


def write():
    a,b = read(DRIVER/'renders/fit_measurements.json'),read(B_PATH/'fit_measurements.json')
    counts = a['mesh_counts']
    ap,bp = a['bone_heads_world'], b['bone_heads_world']
    def bend(points, names):
        return angle(*(points['DRIVER:RIG_'+name] for name in names))
    elbow = [bend(p,('Arm_R','ForeArm_R','HAND_R')) for p in (ap,bp)]
    knee = bend(ap,('Leg_R','Shin_R','Hill_R'))
    back = 180-angle(ap['DRIVER:RIG_Nek'],ap['DRIVER:RIG_Hips'],
                     [ap['DRIVER:RIG_Hips'][0],ap['DRIVER:RIG_Hips'][1],ap['DRIVER:RIG_Hips'][2]-1])
    assert not a['contacts'] and not b['contacts']
    assert all(len(d['steering']['table']) == 19 and d['mesh_counts']['cockpit_triangles'] <= 70000 for d in (a,b))
    cushions = '\n'.join(f"| {n.split(' | ')[-1]} | {v['maximum_sink_mm']:.3f} | {b['seat'][n]['maximum_sink_mm']:.3f} |"
                         for n,v in a['seat'].items() if 'cushion' in n)
    belts = '\n'.join(f"| {n.split(' | ')[-1]} | {v['maximum_upper_mm']:.3f} | {b['harness'][n]['maximum_upper_mm']:.3f} |"
                     for n,v in a['harness'].items())
    static = statics(a,b)
    notes = grip_notes(a,b)
    brake = read(DRIVER/'renders/brake_measurements.json')['三角形間の距離_mm']
    text = f"""## 依頼 04b　1.30倍の外装に合わせた運転席

身長1.700 mの03b運転手を、鉛直から {back:.2f}° の背もたれに座らせた。左右の手を同じ握り位置に固定して全舵角を通すと、両案とも腕の条件を外れる。A・Bの採用は選択待ち。主ファイルにはAを置き、Bは別ファイルで開ける。

| 案 | ハンドルの位置と意図 | 参照と運転席視点 | モデル・測定値 |
|---|---|---|---|
| A　前方視界優先 | 軸は下へ4.5°。調査時と同じ肩からの距離を取り、リムの向こうの近い路面まで見通す | [Aの比較](compare/cockpit_side_by_side.png) | [AのBlenderモデル](dash_emperor_cockpit.blend)・[測定JSON](../driver/renders/fit_measurements.json) |
| B　持ち替えまでの舵角優先 | 軸は水平。ハブをAから50.1 mm手前、37.6 mm上へ移す。低い側の手と太腿の距離を取り、反対側の握りに腕が届きやすくした | [Bの比較](variants/close_reach/compare/cockpit_side_by_side.png) | [BのBlenderモデル](variants/close_reach/dash_emperor_cockpit.blend)・[測定JSON](variants/close_reach/fit_measurements.json) |

{notes}

### 取付点と姿勢

世界座標は m、前が +Y、車の右が +X、上が +Z。軸のみ無次元。骨盤の関節 `RIG_Hips` は {triplet(ap['DRIVER:RIG_Hips'])}。リグは下表の `DRIVER_HIP` に `RIG_Center` を合わせる。座席のしわが `SEAT_H_POINT`。立ち姿から骨を回して着座させた。骨の拡縮は使っていない。

| 部位 | A (X, Y, Z) | B (X, Y, Z) |
|---|---|---|
{placement(a,b)}

右膝の内角は {knee:.1f}°。右肘はA {elbow[0]:.1f}°、B {elbow[1]:.1f}°。右肩からハブまではそれぞれ {a['shoulder_to_hub_m']:.4f} m、{b['shoulder_to_hub_m']:.4f} m。リム中心線の半径は両案とも全周161.7 mm。座席のしわから踏み面までの距離はクラッチ {a['h_to_pedals_m']['Clutch']:.4f} m、ブレーキ {a['h_to_pedals_m']['Brake']:.4f} m、アクセル {a['h_to_pedals_m']['Throttle']:.4f} m。

### 合格条件と実測

中立で人体と運転席、人体と外装、運転席と外装を総当たりした。評価済み三角形の面交差と閉殻への内包はA {len(a['contacts'])} 組、B {len(b['contacts'])} 組。距離は頂点対面・辺対辺を含む最短値。単位は路面の行を除いて mm。操舵中の腕の結果は後掲。

| 相手 | 条件 | A | B |
|---|---|---:|---:|
{static}

靴底の微小すき間は踏面の法線方向に設けた計算上の余白。中立の左足はクラッチ、右足はアクセルに置いた。いずれも平面の穴を除いた実際の踏面を測った。別に、右足をブレーキに置き、左靴を靴の幅方向に16 mm外へ寄せて踏面上で21°内向きにした姿勢を測った。この姿勢で左靴底とクラッチ {brake['左靴底 / 踏面']:.6f} mm、右靴底とブレーキ {brake['右靴底 / 踏面']:.6f} mm、左右の靴同士 {brake['左右の靴']:.3f} mm。踏み替え途中の軌道は検査対象外。[ブレーキ姿勢の全測定値](../driver/renders/brake_measurements.json)

### 車室・操作系の変更

- 側面の内張り、ケージ、キャノピー内枠、後部隔壁、縞板を原点まわりに1.30倍にした。床を下げた量は **0 mm**。縞目の頂部は地上 {a['floor_top_m']:.6f} m。床板と外装の仮床は3.900 mm、仮床を除いた実際の下回りと床板は32.500 mm（駆動軸のカラー）、張り出した踵板と前デフは17.246 mm。
- 足元は前デフを避けて床を上げ、すねの外側を囲う側壁と前端の隔壁を設けた。目から足元入口の41列×25段に向けた視線は1,025本すべて車内面に当たった。座面は骨盤下から支え、腰・胸・後頭部の支持面をそれぞれ実体に沿わせた。左右のランナーは長さ347、幅22、厚さ10 mm。前後のシューと厚さ4 mmの側板で殻を支える。
- 平らな計器盤に左から油圧・回転・水温・燃料の4計器を取り付けた。各針の軸は (0, 0.96543, −0.26067)。回転計は12時から時計回りで −132°が0、+132°が10。油圧・水温・燃料の両端は −90°〜+90°、静止位置は順に −90°、−90°、−67.5°。文字は既存の計器印刷だけを使う。
- シフトは右側に置き、レバーを前へ傾けて、銀色のノブが運転手の袖の内側から見えるようにした。リム下半分の {a['eye_visibility']['lower_rim']['tested']} 点、下スポークの {a['eye_visibility']['lower_spoke']['tested']} 点への視線は両案で全点通る。4計器、赤いキルスイッチ、5本のトグルにも個々に視線が通る。着座時は両脚がペダル前に写る。
- 運転席 {counts['cockpit_triangles']:,} 三角形、外装込み {counts['cockpit_triangles']+counts['exterior_triangles']:,}、1メッシュ最大 {counts['cockpit_max_vertices']:,} 頂点。両案とも `interior_` 材質 {a['materials']} 種、パック画像 {len(a['packed_images'])} 枚。開いた殻 {a['winding_closed_open'][1]} 組。

### 座席とベルト

殻の厚みは4.0 mm。表裏の対応頂点を各断面の押し込み方向で測ると、太腿・骨盤の詰め物は8.9〜17.9 mm、腰は8.9〜22.9 mm、胸とヘッドレストは13.9〜22.9 mm。薄い部分は縁の縫い返し。硬いシェル・縁・取付金具と体の交差は0組。

| クッション | A 沈み最大 mm | B 沈み最大 mm |
|---|---:|---:|
{cushions}

肩帯の中心は車幅中心から左右81 mm。体が肩を前に出したときも帯がスーツを突き抜けない位置に通した。帯の末端は22 mm幅でバックルの外縁へ通し、銀色上面を腹の前に出した。運転手視点からバックルは薄い楕円に見える。

体に載る帯・金具では、着衣への最近距離を三角形の内部まで細分した。表は未サンプル点まで含む浮きの上限。中立では各部の交差0組。

| 部品 | A 浮き上限 mm | B 浮き上限 mm |
|---|---:|---:|
{belts}

## A　4.5°の操舵検査

{summarize_angles(a)}

{steering_tables(a)}

## B　水平軸の操舵検査

{summarize_angles(b)}

{steering_tables(b)}

### 撮影と再生成

[外観・左側面](render_side_left.png) ／ [外観・左斜め前](render_front34_left.png) ／ [着座・左側面](../driver/renders/fit_side_left.png) ／ [着座・左斜め前](../driver/renders/fit_front34_left.png)

リポジトリのルートで順に実行すると、承認済みの前後優先の運転手、両案の運転席、実測値・画像・報告を再生成できる。

```sh
/opt/homebrew/bin/blender -b --factory-startup --python-exit-code 1 --python design/driver/scripts/build_driver.py -- --model-only
/opt/homebrew/bin/blender -b --factory-startup --python-exit-code 1 --python tools/check_driver.py -- --blend design/driver/dash_emperor_driver.blend --json design/driver/renders/check_driver.json
/opt/homebrew/bin/blender -b --factory-startup --python-exit-code 1 --python design/cockpit/scripts/build_cockpit.py
/opt/homebrew/bin/blender -b --factory-startup --python-exit-code 1 --python design/cockpit/scripts/build_cockpit.py -- --close-reach
/opt/homebrew/bin/blender -b --factory-startup --python-exit-code 1 --python design/driver/scripts/brake_fit.py
python3 -B design/cockpit/scripts/report04b.py
```
"""
    amend(COCKPIT/'report.md',text,'現行の座標・測定値・着座画像は[依頼03c](#refit03c)に掲載。以下の旧仕様は依頼02・03時点の記録。')
    driver_report = f"""## 依頼 04b　1.30倍外装での着座確認

03b本体の身長は1.700 m。スーツは承認済みの前後優先。保存済みフレーム2を読み、骨盤を {triplet(ap['DRIVER:RIG_Hips'])} に置いて背もたれ {back:.2f}° で着座させた。左右の靴をペダル、両手をリムの9時・3時に合わせて実メッシュを評価した。アセットの検査 `tools/check_driver.py` の指摘は {read(DRIVER/'renders/check_driver.json')}。

[運転手視点](renders/fit_eye.png) ／ [左側面](renders/fit_side_left.png) ／ [左斜め前](renders/fit_front34_left.png) ／ [Bの運転手視点](../cockpit/variants/close_reach/compare/driver_eye.png)

運転手視点で隠したのはヘルメット・バイザーの2メッシュと首元の布地。外からの2方向は着用状態で撮影した。

| 着座時の検査 | 条件 | A | B |
|---|---|---:|---:|
{static}

右足をブレーキに置いた別姿勢でも、靴底と踏面は右 {brake['右靴底 / 踏面']:.6f} mm、左右の靴は {brake['左右の靴']:.3f} mm離れる。[ブレーキ姿勢の測定値](renders/brake_measurements.json)。

中立での体×運転席の交差一覧はA `{a['cockpit_contacts']}`、B `{b['cockpit_contacts']}`。体または運転席×外装もA `{a['exterior_contacts']}`、B `{b['exterior_contacts']}`。クッションはいずれも沈み0 mm。帯と金具の浮きの上限はA {max(v['maximum_upper_mm'] for v in a['harness'].values()):.3f} mm、B {max(v['maximum_upper_mm'] for v in b['harness'].values()):.3f} mm。

{notes}

両手を固定した操舵時の条件外の角度・交差は[運転席レポートの角度別実測](../cockpit/report.md#refit04b)に掲載した。[Aの測定JSON](renders/fit_measurements.json) ／ [Bの測定JSON](../cockpit/variants/close_reach/fit_measurements.json)。
"""
    amend(DRIVER/'report.md',driver_report,'現行モデルの帯・着座位置・交差の一覧は[依頼03c](#refit03c)に掲載。次の03bの測定値は手直し前の記録。')


if __name__=='__main__':
    write()
