"""保存した着座検査から、運転席レポートの03c節を更新する。"""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ANCHOR = '<a id="refit03c"></a>'

def coord(p):
    return '('+', '.join(f'{v:.6f}' for v in p)+')'

def validate(d):
    gaps=d['static_clearance']
    assert not d['contacts'],d['contacts']
    assert d['swept_wheel_exterior_sphere_mm']['clearance_lower_bound']>0
    assert all(v['certified'] for v in d['steering']['continuous'].values()),d['steering']['continuous']
    assert min(gaps[k]['mm'] for k in ('dashboard','enclosure','column'))>=10
    assert min(v['mm'] for k,v in gaps.items() if k.startswith('helmet_'))>=20
    assert max(x['maximum_upper_mm'] for x in d['harness'].values())<=10
    assert all(x['maximum_sink_mm']==0 for x in d['seat'].values())
    assert max(d['sole_pedal_mm'].values())<=.05 and min(d['sole_pedal_mm'].values())>0
    assert all(v['outside_mm']==0 for v in d['toe_box_sides'].values())
    assert d['nose_legs_abs_x_mm']<=150
    assert all(.85<=x<=.95 for x in d['h_to_pedals_m'].values())
    assert .45<=d['shoulder_to_hub_m']<=.55
    assert len(d['steering']['table'])==19
    view=d['eye_visibility']
    assert all(v['visible']>0 for v in view.values())
    assert all(view[k]['visible']==view[k]['tested'] for k in ('lower_rim','lower_spoke'))
    counts=d['mesh_counts']
    assert counts['cockpit_triangles']<=70000 and counts['cockpit_triangles']+counts['exterior_triangles']<=300000
    assert counts['cockpit_max_vertices']<=60000
    assert d['winding_closed_open'][1]==0

def write(d):
    if "rim_sight" in d:
        from report04b import write as current_report
        return current_report()
    validate(d)
    gaps=d['static_clearance']
    g=lambda name:gaps[name]['mm']
    visible=d['eye_visibility']
    proof=d['steering']['continuous']
    markers=dict(d['markers'])
    markers['股関節の中点（RIG_Hips）']=d['bone_heads_world']['DRIVER:RIG_Hips']
    markers.update({k+' 踏み面中心':v for k,v in d['pedal_centres'].items()})
    rows='\n'.join(f'| {k} | {coord(v)} |' for k,v in markers.items())
    sweep='\n'.join(f"| {r['degrees']:+d}° | {r['thigh_knee_abdomen_mm']:.4f} | {r['other_body_mm']:.4f} | {r['gloves_mm']:.4f} |" for r in d['steering']['table'])
    sections={'thigh':'腿','pelvis':'骨盤','lumbar':'腰','thoracic':'背中','headrest':'ヘッドレスト'}
    cushions='\n'.join(f"| {jp} | {d['seat']['Bucket | '+en+' cushion']['maximum_sink_mm']:.3f} |" for en,jp in sections.items())
    belts='\n'.join(f"| {name.split(' | ')[1]} | {v['maximum_sample_mm']:.3f} | {v['maximum_upper_mm']:.3f} |" for name,v in d['harness'].items())
    counts=d['mesh_counts']
    car='\n'.join(f"| {k[3:]} | {v['mm']:.3f} | {' ／ '.join(n.replace(' | ','・') for n in v['pair'])} |" for k,v in gaps.items() if k.startswith('外装・'))
    text=f"""{ANCHOR}

## 依頼 03c　実モデルに合わせた運転席

運転手4メッシュをフレーム2から着座させ、運転席{counts['cockpit']}メッシュと外装{counts['exterior']}メッシュを照合した。中立の交差は0組。±270°の連続操舵でもハンドルと体・手袋の交差は0組だった。[完成イメージと実際の目から見た運転席](compare/cockpit_side_by_side.png) ／ [測定値のJSON](../driver/renders/fit_measurements.json)

### 取り付け位置

単位は m。+X は右、+Y は車の前、+Z は上。下表は納品ファイルを開き直したワールド座標である。

| 基準点 | (X, Y, Z) |
|---|---|
{rows}

操舵軸のローカル +Z は **{coord(d['wheel']['axis'])}**。9時・3時の革リム断面中心は X = ±0.16170 m、断面幅27.00 mm、軸方向の厚さ30.42 mm。03bで握ったリム・スポーク・ハブをそのまま取り付けた。肩とハブ中心の距離は {d['shoulder_to_hub_m']:.5f} m。座面の谷からクラッチ、ブレーキ、アクセルまでは順に {', '.join(f'{v:.5f}' for v in d['h_to_pedals_m'].values())} m。

### 変更した箇所

- 骨盤・胸・首の角度を調整し、実際のスーツの下面に沿って座面と背もたれを成形した。座面の谷とリグの配置点を別々の空にした。左右の大腿骨頭の中点は表の `RIG_Hips` にある。
- ハンドル中心を13 mm手前・76 mm上へ移し、軸を前方水平から下へ60°傾けた。コラムを短くし、自在継ぎ手から計器盤裏へ中間軸を通した。
- 計器は左から油圧・回転数・水温・燃料。腕越しに左右のスイッチが見えるよう計器盤の両端を手前へ曲げた。4個の計器の直径は従来と同じ。両手はリムの9時・3時を握る。
- 両足の靴底と踏み面をそろえた。クラッチとアクセルはつま先の外向き角にも合わせている。すねは既存の側壁内を通り、左右へのはみ出しは各0 mm。
- 4本のハーネスと金具を着衣表面に沿って配置した。固定板から肩・腰を通った帯が腹の上の丸いバックルに集まる。

### 合格条件と実測値

距離は mm。非交差の面間距離には、頂点と面、辺と辺の最近接を含む。中立では面の交差と閉じた殻への内包も検査した。

| 対象 | 条件 | 実測 |
|---|---|---|
| ハンドルと体 | 全角度で交差0、太腿・膝・腹は15以上 | 全角度で {proof['thigh_knee_abdomen']['lower_bound_mm']:.4f} 以上。その他の体は {proof['other_body']['lower_bound_mm']:.4f} 以上、手袋は {proof['gloves']['lower_bound_mm']:.4f} 以上 |
| 計器盤・裏の囲い・コラム | 各10以上 | 計器盤 {g('dashboard'):.3f}、裏の囲い {g('enclosure'):.3f}、コラム {g('column'):.3f} |
| 足元と靴 | 交差0、靴底が踏み面に接する | 床 {g('floor'):.3f}、側壁は左 {g('side_wall_L'):.3f}・右 {g('side_wall_R'):.3f}。靴底と平板は左 {d['sole_pedal_mm']['Clutch']:.5f}・右 {d['sole_pedal_mm']['Throttle']:.5f}。03bと同じ約0.04 mmの接触相当すき間を設けた |
| 座席 | 硬い部分は交差0、布・クッションの沈み15以下 | シェル・縁・固定部とも交差0、全クッション0.000 |
| 4本の帯と金具 | 交差0、浮き10以下 | 交差0。全表面の浮きの上限は最大 {max(x['maximum_upper_mm'] for x in d['harness'].values()):.3f} |
| ヘルメット・バイザー | 各20以上 | 2メッシュのうち近い側で、屋根 {g('helmet_roof'):.3f}、吸気 {g('helmet_intake'):.3f}、ケージ {g('helmet_cage'):.3f}、ヘッドレスト {g('helmet_headrest'):.3f} |
| 全外装 | 運転席・運転手の双方で交差0 | 運転席 {g('cockpit_exterior'):.3f}、運転手 {g('driver_exterior'):.3f}、交差0組 |

足元の囲いが一定幅になる Y ≥ 0.690 m では、脚と靴の面は中心線から最大 {d['nose_legs_abs_x_mm']:.3f} mm に収まる。脚・靴と前アーム・ピボットの最短距離は {g('脚と前アーム・ピボット'):.3f} mm、ダンパー・ばね {g('脚とダンパー・ばね'):.3f} mm、タイロッド・継手 {g('脚とタイロッド・継手'):.3f} mm、ノーズ裏面 {g('脚とノーズ裏面'):.3f} mm、前デフ {g('脚と前デフ'):.3f} mm。

### 操舵角ごとの最短距離

単位は mm。指をリムに置いた着座姿勢を固定し、`STEER_HR` 配下の全メッシュをローカルZ軸回りに回した。太腿・膝・腹を含む群には、脚・胴にまたがる縫い目の三角形も含めた。

| 角度 | 太腿・膝・腹を含むスーツ | その他の体・頭・靴 | 手袋 |
|---:|---:|---:|---:|
{sweep}

30°の測定間では、リム外周の点が動き得る最大距離を両端の測定値から引き、必要な区間を二分した。周期内で計 {d['steering']['unique_angle_samples']} 角度を評価した。手袋は全周を回る部品の半径と軸方向位置を包む領域でも照合した。コラムの取付部を除いた車内固定部品に対しても、回転するハンドルの全角度で正のすき間を確認した。上表は各角度の距離、合格条件表の数値は角度間を含む保証下限である。

### 座席の沈みとハーネスの浮き

| 表皮を含むクッション | 体の最大の沈み (mm) |
|---|---:|
{cushions}

シェルの表皮・縁の縫い目も沈みは0.000 mm。帯については、着衣表面から最も遠い点を調べた。三角形を細分して実際に測った最大値と、未サンプルの面内部を含めた上限を併記する。

| 帯・金具 | 最大観測値 (mm) | 全面の上限 (mm) |
|---|---:|---:|
{belts}

### 視界

[運転席](compare/driver_eye.png) ／ [左側面](../driver/renders/fit_side_left.png) ／ [左斜め前](../driver/renders/fit_front34_left.png)

顔のない03bモデルに対し、バイザー開口の上半分に両目の中点を設定した。そこから車体前方へ {d['eye_forward_to_visor_mm']:.3f} mm でバイザーの実面に届く。頭と首布は運転席からの撮影時だけ隠した。下リムの三角形中心 {visible['lower_rim']['visible']} 点と下スポーク {visible['lower_spoke']['visible']} 点への視線は、全点でスーツや太腿に遮られなかった。4枚の文字盤、赤いカバー、5本のトグルそれぞれに視線が通り、着座画像で左右の腰帯と銀色のバックルが見える。

{d['sight_lines']}

参照画は無人で、ペダルまで見下ろせる。今回の着座画像では両脚がペダルを隠し、左右の袖も写る。回転計下部の印字の一部は横スポークに重なる。画面上端に写る白い部分は、外装メッシュ `Scoop plinth` の下面である。

### 外装との距離・予算

ハンドル全体を包む、ハブ中心・半径 {d['swept_wheel_exterior_sphere_mm']['radius']:.3f} mm の球と外装を照合した。ハンドルがどの角度でも、最寄りの外装 `{d['swept_wheel_exterior_sphere_mm']['nearest_part']}` まで {d['swept_wheel_exterior_sphere_mm']['clearance_lower_bound']:.3f} mm 以上ある。

| 外装の区分 | 運転席との最短距離 (mm) | 最も近い組 |
|---|---:|---|
{car}

運転席 {counts['cockpit_triangles']:,} 三角形、外装 {counts['exterior_triangles']:,} 三角形、合計 {counts['cockpit_triangles']+counts['exterior_triangles']:,} 三角形。1メッシュの最大は {counts['cockpit_max_vertices']:,} 頂点。{d['materials']} 材質すべてが `interior_` で始まる。{d['winding_closed_open'][0]:,} 閉殻の巻き順と向きを検査し、開いた殻は0組。文字は既存の計器印刷を使用した。

### 03cの再生成

リポジトリのルートで次を実行する。1行目で運転手と立ち姿、2行目で運転席・着座測定・撮影・この節を作り直す。

```sh
/opt/homebrew/bin/blender -b --factory-startup --python-exit-code 1 --python design/driver/scripts/build_driver.py -- --standing-only
/opt/homebrew/bin/blender -b --factory-startup --python-exit-code 1 --python design/cockpit/scripts/build_cockpit.py
```
"""
    p=ROOT/'cockpit/report.md'
    history=p.read_text().split(ANCHOR)[0].rstrip()
    nav='現行の座標・測定値・着座画像は[依頼03c](#refit03c)に掲載。以下の旧仕様は依頼02・03時点の記録。'
    if nav not in history:
        first,tail=history.split('\n',1)
        history=first+'\n\n'+nav+'\n'+tail
    p.write_text(history+'\n\n'+text.strip()+'\n')

if __name__=='__main__':
    write(json.loads((ROOT/'driver/renders/fit_measurements.json').read_text()))
