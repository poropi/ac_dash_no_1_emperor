"""Write the measured handoff alongside the asset and its photographs."""
from math import degrees, atan
import bpy
from mathutils import Vector
from photography import DRIVER_LENS_MM


def triplet(v):
    return '('+', '.join(f'{k:.5f}' for k in v)+')'


def wheel_coverage(eye,hub):
    axis=(hub-eye).normalized()
    points=[]
    for ob in bpy.data.objects['STEER_HR'].children_recursive:
        for vertex in ob.data.vertices:
            delta=ob.matrix_world@vertex.co-eye
            points.append(.5+delta.x/(delta.dot(axis)*36/DRIVER_LENS_MM))
    return 100*(max(points)-min(points))


def report(out,measurements):
    objects=bpy.data.objects
    position=lambda name:objects[name].matrix_world.translation
    eye=position('DRIVER_EYE')
    hip=position('SEAT_H_POINT')
    hub=position('STEER_HR')
    rows=[]
    for name,description in [
        ('COCKPIT_HR','運転席一式'),('DRIVER_EYE','両目の中点'),('SEAT_H_POINT','座面後端の谷の中央'),
        ('STEER_HR','ハブ中央。ローカル +Z がコラムの奥向き'),
        ('ARROW_OIL','油圧計の針の支点'),('ARROW_RPM','回転計の針の支点'),
        ('ARROW_TEMP','水温計の針の支点'),('ARROW_FUEL','燃料計の針の支点')]:
        ob=objects[name]
        axis=ob.matrix_world.to_quaternion()@Vector((0,0,1))
        rows.append(f"| `{name}` | {description} | {triplet(position(name))} | {triplet(axis)} | {degrees(ob.matrix_world.to_euler().x):.3f}° |")
    body=f"""# ダッシュ1号エンペラー　運転席

[運転席の Blender ファイル](dash_emperor_cockpit.blend) に中央1席と操作系を収めた。外装の仮床は地上355 mm。縞板の下面を地上358 mmに置き、外装の床を付けたまま重ねられる。

[運転席から前を見る](compare/driver_eye.png) ／ [参照画との左右比較](compare/cockpit_side_by_side.png) ／ [外装と合わせた左斜め前](render_front34_left.png) ／ [左側面](render_side_left.png)

## 部品

| 部位 | 形状と配置 |
|---|---|
| 座席 | 車幅中央の黒い布張りバケット。腰・脇・肩の張り出し、分割クッション、ヘッドレスト、左右の肩ベルト通し穴、側板とスライドレールを造形した。 |
| ハーネス | 肩2本は背もたれの穴を通り、腰2本は側方から寄せる。赤い織り帯、調整金具、銀色の丸形ロータリーバックルを座面に置いた。 |
| ステアリング | 黒い革巻きリムに継ぎ目と縫い目。銀色の3本スポークには各2個の貫通穴がある。黒いハブの周囲に6本の固定ねじを配した。コラム、蛇腹、支持具は車体側に固定。 |
| 計器盤 | 黒い板と裏箱、上面のひさし、縁ゴム。左から油圧、回転計、水温、燃料。巻き締めた金属縁、透明カバー、文字盤、針を個別に造形した。左端の赤いキルスイッチの隣にトグル2個、右下に3個。 |
| シフト | 座席右の箱に長穴のある金属カバーを載せ、溝の底、取付ねじ、レバー、ロックナット、銀色の球形ノブを造形した。 |
| ペダル・床 | 左からクラッチ・ブレーキ・アクセル。穴あきの踏面、アーム、軸、軸受け、基台を設けた。床は対の突起を交互に振った縞板。前面・側面の隔壁で足元を閉じた。 |
| 側面・枠 | 白い内張りと黒いキックプレート。内側のサイドバーは外装ケージに合わせた黒塗装の丸管で、直径36 mm。風防左右には黒い内側押さえと止めねじがある。外装の主ロールケージと青いキャノピーは外装ファイル側にある。 |

## 取り付け座標と軸

単位は m。原点は車幅の中央・前後車軸の中点直下の地面。+X は車の右、+Y は前、+Z は上。表の位置と単位ベクトルはワールド座標。表の取付 X 回転は車体に対する軸の傾き。固定した親の空でこの傾きを与え、操舵・針5個の可動ノード自体はローカル XYZ 回転がすべて0°の姿勢で保存した。後工程では可動ノードの Z 回転チャンネルに作動角を指定できる。

| 空オブジェクト | 用途 | 位置 (X, Y, Z) | ローカル +Z の向き | 取付 X 回転 |
|---|---|---|---|---:|
{chr(10).join(rows)}

`STEER_HR` のローカル Z 回転差0°で横2本・下1本のスポークが正立する。各 `ARROW_*` の子は針と支点金具で、文字盤・外周・透明カバーは車体側に固定している。

### 文字盤の角度と針の初期位置

運転席から見て12時を0°、時計回りを正とする。下表の角度は文字盤上の絶対角。作動時に親へ加える角度は「目的の目盛り角 − 静止角」。

| 針 | 主目盛りと角度 | 静止値と針の向き |
|---|---|---|
| RPM | 0 が −132°、1,000 r/min ごとに +26.4°。8,000 は +79.2°でここから赤、10,000 は +132° | 0 r/min、−132° |
| OIL | 0・200・400・600・800 kPa が順に −90°・−45°・0°・+45°・+90° | 0 kPa、−90° |
| TEMP | 40・60・80・100・120 °C が順に −90°・−45°・0°・+45°・+90° | 40 °C、−90° |
| FUEL | E が −90°、½ が0°、F が +90°。その間を等分 | ⅛、−67.5° |

## 着座と参照画像との差

ヘルメット込みで身長1.70 mの成人を想定し、腰を低く、背もたれを肩にかけて後方に寝かせた。目は腰の基準点から後ろへ {(hip.y-eye.y)*1000:.0f} mm、上へ {(eye.z-hip.z)*1000:.0f} mm。肩の後ろのクッションにはくぼみを設けた。目の真上には透明なキャノピーの後方に続くカウルと、その内側の吸気管がある。下記の頭部検査は設計用の寸法によるもので、実際に使う運転手モデルの手足・着座姿勢は次工程で合わせる。

| 視点 | 確認できるもの | 参照画像との差と理由 |
|---|---|---|
| 運転席 | 両目の中点からハブへ向けた水平画角 {degrees(2*atan(36/(2*DRIVER_LENS_MM))):.1f}°。リムの投影幅は画面幅の {wheel_coverage(eye,hub):.1f}%（参照画は約31%）。4計器、左右のスイッチ、右のゲート、縞板と赤いベルトが入る。 | 低い視点と外装の前窓下端によってノーズ上面は細帯状に見え、参照画ほど前輪が見えない。前へ移した3枚のペダルの中央は計器盤に隠れる。 |
| 座面・足元 | 実際の目の位置から、無人の座面に置いたバックルと肩・腰の帯が見える。 | 肩の安全帯は実際に背もたれの穴へ戻るため、画面下に赤い帯が長く写る。床の突起は形状で表現し、布・革・金属の微細な凹凸にはパックした繰り返し画像を使った。参照写真にある泥汚れや個々の擦り傷の分布は再現していない。 |
| 左斜め前・左側面 | 外装と同じ撮影位置。青い窓越しに見える運転席上部と窓枠の位置関係を確認できる。 | 側面では低い着座位置、後部の不透明な側板、ガラスの映り込みで座席の露出が少ない。背景の整備庫・砂利は視線と縮尺の確認用に組んだ撮影セット。 |

"""
    regen="""
## 再生成

リポジトリの最上位で次を実行する。

```sh
/opt/homebrew/bin/blender -b --python design/cockpit/scripts/build_cockpit.py
```

Blender 5.2.2 LTS と EEVEE を使用。文字盤印刷・比較画像の合成は macOS の `/usr/bin/python3` と Pillow、三角形間距離の計算は NumPy・Numba を使う。距離検査の Python は `COCKPIT_AUDIT_PYTHON` でも指定できる。ビルドは運転席単体を保存してから、外装をメモリ上でリンクし、干渉検査・撮影・本レポートの生成を行う。
"""
    (out/'report.md').write_text(body+measurements+'\n'+regen)
