# AC／CSP でむき出しのサスペンション部品を車輪と一緒に動かす方法（調査メモ）

- 調査日: 2026-11-29（サブエージェントによる Web 調査。ファイル・ゲームでの試験はしていない）
- 「出典あり」は一次資料（Kunos SDK 文書・CSP wiki・CSP 既定設定）で裏が取れた点、「推測」は試していない点

## 結論

- アーム・タイロッド・ダンパーは AC 本体の `DIR_` 方式で動かす（CSP 不要）。ダミー `X` が、ダミー `DIR_X` の位置へ毎フレーム軸を向ける。DIR_ の回転は無視される。【出典あり】
- ばねの伸縮は `DIR_` ではできない。Kunos の COMPLEX テンプレートは ksanim のスケール Y を使う。CSP の `[ANIMATION_...]` に `INPUT = SUSP_TRAVEL` を入れるか、車の Lua で縮める（組み合わせは推測）。
- CSP の ext_config に「アームを車輪に追従させる専用の節」は見つからなかった（`[SUSPENSION_...]`・`[TWEAK]`・wishbone・driveshaft で検索）。「存在しない」ではなく「見つからなかった」。

## 1. AC 本体のノード

- 全 LOD に必須: `SUSP_*`・`WHEEL_*`・`DISC_*`・`COCKPIT_LR`・`STEER_LR`。【出典あり】
- `SUSP_*` は `WHEEL_*` と同じ位置に置く。【出典あり】
- どちらも上下動と操舵で動き、自転するのは `WHEEL_*`（と `DISC_*`）だけ。【二次資料: Content Manager のコード、フォーラム、手元の HT81S の kn5】
- `HUB_*` は手で動かすサスペンションかド・ディオン車軸用。【出典あり】
- 位置は suspensions.ini の幾何で決まる。ダブルウィッシュボーンでは、モデルと幾何を合わせるのがよいとされる。【フォーラム】
- サスペンションの ksanim 方式（`car.ini [GRAPHICS] USE_ANIMATED_SUSPENSIONS=1`、`car_susp_LF.ksanim` など）は決まった軌跡で動く。そのため、セットアップのキャンバーが見た目に出ない。【出典あり】
- ドライブシャフトは `TRANSMISSION_L_1`・`TRANSMISSION_R_1`… という名前を付ければ自動で回る（X 軸まわり、Z を前へ向ける）。L と R しか区別が無いので、四駆の前後の扱いは不明。【出典あり／四駆は不明】

出典:
- Kunos SDK 文書（AC_Pipeline_PUB_Rev2.0 の書き起こし）: https://docs.assetto.cn/en/pipeline/03-scene-structure 、https://docs.assetto.cn/en/pipeline/07-animations
- Content Manager の車輪ノードの扱い: https://github.com/gro-ove/actools/blob/master/AcTools.Render/Kn5Specific/Objects/Kn5RenderableCar.Wheels.cs
- フォーラム: https://overtake.gg/threads/ac-modding-questions-thread.129295/page-111

## 2. CSP で使えるもの（どれも間接的）

- `[ANIMATION_...]`: ksanim を入力値で動かす（`FILE`・`INPUT`・`INPUT_SELECTOR`・`INPUT_AS_PROGRESS`・`INPUT_LUT`）。`SUSP_TRAVEL` は 4 輪ぶんの入力。https://github.com/ac-custom-shaders-patch/acc-extension-config/wiki/Cars-%E2%80%93-Animations 、https://github.com/ac-custom-shaders-patch/acc-extension-config/wiki/Cars-%E2%80%93-Instruments-inputs
- `[NODE_ADJUSTMENT_...]`: ノードの付け替えと表示の切り替え。https://github.com/ac-custom-shaders-patch/acc-extension-config/wiki/Cars-%E2%80%93-Node-adjustments
- `[SCRIPT_...]`: 車の見た目用の Lua。https://github.com/ac-custom-shaders-patch/acc-lua-sdk/blob/main/lib_scene.lua
- `[WHEEL_LF, …] IS_OPEN = 1`: むき出しの車輪用（タイヤの煙）。https://github.com/ac-custom-shaders-patch/acc-extension-config/wiki/Cars-%E2%80%93-Wheels

## 3. ピボットと軸

- ダミーの原点が回転の中心。メッシュは必ずダミーの子にし、ダミーを動かしてメッシュは動かさない。【出典あり】
- 腕のピボットは車体側に置き、`DIR_` は相手側（`SUSP_` の子）に置く。タイロッドは逆に、キャリパー側にピボット、車体側に `DIR_` を置く。https://cimmerian.gitbook.io/assetto-corsa-conversion/animation/suspension
- **DIR_ を向く軸の符号は資料ごとに食い違う**: Kunos 文書は −X、Content Manager のコードは +X（Y を上に保つ）、gitbook は「X」。どちらかはゲームで試して決める。
- ダンパーの上下は、2 つの部品を互いに向け合わせ、入れ子にして伸縮を見せる（推測）。

## 4. 例

- x4fab（Content Manager・CSP の作者）による DIR_ Helper for 3ds Max と解説: https://ascobash.wordpress.com/2016/02/04/dir_-helper-for-3ds-max/ 、https://ascobash.wordpress.com/2016/03/27/how-to-animate-suspension-using-that-script-and-dir_-feature/
- フォーラム（抜粋のみ）: https://www.overtake.gg/threads/suspension-in-ac.147280/ 、https://www.overtake.gg/threads/suspension-animation.221868/

## 5. 落とし穴

- CSP が無くても DIR_ は動く。ばねの伸縮だけ CSP（または Lua）に頼るので、CSP が無いとばねは長さ固定。
- LOD B にも、LOD A と同じダミーの名前と階層が要る。【出典あり】
- メッシュに子を持たせると AC が落ちる（Vault の既存知見）。空の `DIR_` ノードが書き出しで消えないことを確かめる。
- 実行時、車輪とサスペンションのノードは `BODYTR` の外へ移される。`SUSP_` は最上位に置く。
- リプレイで崩れる例がある（CSP の Kunos GT40 設定の `HIDE=`）。https://github.com/ac-custom-shaders-patch/acc-extension-config/blob/master/config/cars/kunos/ks_ford_gt40.ini
- `[GRAPHICS_OFFSETS]` は 0 にする。
