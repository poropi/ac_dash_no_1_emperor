# 外装の計測結果

## 寸法

単位は mm。Blender の評価済みメッシュの全頂点を世界座標へ変換して採寸した。タイヤの幅と外径はブロックを含む外接寸法、リム径は白い金属面の外径。白リムの参考径には、拡大前の画像測定範囲 365–377 mm の中央値に車体の倍率を掛けた。

| 項目 | 指定・参考 | 実測 | 差 |
|---|---:|---:|---:|
| 全長（前後端） | 3640.0 | 3639.77 | -0.23 |
| 全幅（モデル全体） | 2015.0 | 2015.00 | -0.00 |
| 全高（接地面から最上部） | 1820.0 | 1820.00 | -0.00 |
| LF 車軸中心 Z（タイヤ形状から） | 409.5 | 409.53 | +0.03 |
| LF タイヤ外径（Z） | 819.0 | 818.21 | -0.79 |
| LF タイヤ外径（Y） | 819.0 | 818.23 | -0.77 |
| LF タイヤ幅 | 260.0 | 260.00 | -0.00 |
| LF 白リム外径（Z） | 482.3 | 483.60 | +1.30 |
| RF 車軸中心 Z（タイヤ形状から） | 409.5 | 409.53 | +0.03 |
| RF タイヤ外径（Z） | 819.0 | 818.21 | -0.79 |
| RF タイヤ外径（Y） | 819.0 | 818.23 | -0.77 |
| RF タイヤ幅 | 260.0 | 260.00 | -0.00 |
| RF 白リム外径（Z） | 482.3 | 483.60 | +1.30 |
| LR 車軸中心 Z（タイヤ形状から） | 461.5 | 461.50 | +0.00 |
| LR タイヤ外径（Z） | 923.0 | 922.24 | -0.76 |
| LR タイヤ外径（Y） | 923.0 | 922.24 | -0.76 |
| LR タイヤ幅 | 351.0 | 351.00 | -0.00 |
| LR 白リム外径（Z） | 482.3 | 483.60 | +1.30 |
| RR 車軸中心 Z（タイヤ形状から） | 461.5 | 461.50 | +0.00 |
| RR タイヤ外径（Z） | 923.0 | 922.24 | -0.76 |
| RR タイヤ外径（Y） | 923.0 | 922.24 | -0.76 |
| RR タイヤ幅 | 351.0 | 351.00 | -0.00 |
| RR 白リム外径（Z） | 482.3 | 483.60 | +1.30 |
| LF/RF トレッド | 1664.0 | 1664.00 | -0.00 |
| LR/RR トレッド | 1664.0 | 1664.00 | -0.00 |
| LF/LR ホイールベース | 2275.0 | 2274.96 | -0.04 |
| RF/RR ホイールベース | 2275.0 | 2274.96 | -0.04 |
| 後輪外側間 | 2015.0 | 2015.00 | -0.00 |
| 左右の下フレーム管下端 | 286.0 | 286.62 | +0.62 |

## 足まわり

4 輪のダミーと DIR 計 60 点を正本と照合した。原点の最大誤差は 0.00016 mm（`ARM_LO_LR`）。動作ダミーの指向軸と指定方向の最大角度差は 0.00002°（`SPRING_RR`）。

実メッシュでは、上下 A アーム各2脚とシャフトの円形端面、タイロッド／トーリンクおよびダンパーの取付アイから 56 箇所の中心を取得した。正本との差は最大 **0.00021 mm**（LF、ARM_LO_IN_F 始端）。

アーム・タイロッドまたはトーリンク・シャフト 16 本について、直属の子メッシュの最遠端を DIR 方向に投影した。目標点を通る平面までの到達不足の最大は 0.0000 mm。伸縮ダンパーは本体とロッドが組で両端を結ぶため、下表では両者の軸方向の重なりを測った。ばねの区間は上の取付中心を 0 とし、下の取付方向を正とする。

| 車輪 | 取付間隔 mm | ばね上端 mm | ばね下端 mm | ロッド差込長 mm |
|---|---:|---:|---:|---:|
| LF | 425.468 | 93.600 | 383.868 | 147.833 |
| RF | 425.468 | 93.600 | 383.868 | 147.833 |
| LR | 420.945 | 93.600 | 379.345 | 152.355 |
| RR | 420.945 | 93.600 | 379.345 | 152.355 |

CSP 用の軸方向距離。各受けの環状平面をメッシュから特定し、アイ中心との距離を測った。

| 車輪 | 上アイ → 上受け m | 下受け → 下アイ m | 静止コイル長 m |
|---|---:|---:|---:|
| LF | 0.093600 | 0.041600 | 0.290268 |
| RF | 0.093600 | 0.041600 | 0.290268 |
| LR | 0.093600 | 0.041600 | 0.285745 |
| RR | 0.093600 | 0.041600 | 0.285745 |

| 前輪 | タイヤ内面の最小 &#124;X&#124; mm | 白リム内面の最小 &#124;X&#124; mm | ダンパー最大半径 mm | 最大となった部品 |
|---|---:|---:|---:|---|
| LF | 702.0002 | 725.4001 | 63.6996 | `CoilWire_LF`（11 メッシュを検査） |
| RF | 702.0002 | 725.4001 | 63.6995 | `CoilWire_RF`（11 メッシュを検査） |

| 車輪 | コイルを含む最大半径 mm | コイル以外の最大半径 mm |
|---|---:|---:|
| LF | 63.6996 | 63.0503 |
| RF | 63.6995 | 63.0503 |
| LR | 63.6994 | 63.0502 |
| RR | 63.6994 | 63.0502 |

各輪の半径には、シリンダー、ロッド、それぞれの配下のばね・受け・アイ、および上下アイの固定金具を含めた。数値判定では浮動小数の座標変換に対して 0.001 mm の丸め幅を設けた。

## 階層・材質・UV・メッシュ予算

ROOT 配下に 273 メッシュ。実際の材質は canopy_blue, chrome, damper_yellow, frame_black, glass_head_reflector, glass_light, glass_light_red, light_emit, metal, paint, plastic_white, rim, trim_black, tyre。

UV 層あり 273/273 メッシュ。塗装 248 三角形の U は 0.00768–0.95542、V は 0.00768–0.98704。辺または点だけの接触を除く重複は 0 対。 実面積で重みづけした異方伸長率（面内の最大伸び÷最小伸び、理想は1）の95百分位は 1.0000、最大は 1.0008。

共有辺で面の向きが食い違う箇所は 0 辺。閉じた 1834 成分で符号付き体積を調べ、内向きは 0 成分。開いた縁または非多様体の辺を含む 66 成分には体積による内外判定を適用していない。

合計 **228,858 三角形**。後日作る運転席に 71,142 三角形を残す。1 メッシュの最大は **4,608 頂点**（`TreadBlocks_LR`）。

### 自動検査の結果

指定範囲の寸法、原点、階層、メッシュ親子、軸方向、前輪内面、ダンパー半径、ばね端、ロッド差込長、UV、三角形・頂点数の各検査に合格した。

## メッシュ別の頂点・三角形数

| メッシュ名 | 親 | 頂点数 | 三角形数 |
|---|---|---:|---:|
| `Accessory pulleys` | `ROOT` | 336 | 660 |
| `AdjusterAndUpperSeat_LF` | `DAMPER_TOP_LF` | 440 | 880 |
| `AdjusterAndUpperSeat_LR` | `DAMPER_TOP_LR` | 440 | 880 |
| `AdjusterAndUpperSeat_RF` | `DAMPER_TOP_RF` | 440 | 880 |
| `AdjusterAndUpperSeat_RR` | `DAMPER_TOP_RR` | 440 | 880 |
| `BallPinLO_LF` | `ARM_LO_LF` | 12 | 20 |
| `BallPinLO_LR` | `ARM_LO_LR` | 12 | 20 |
| `BallPinLO_RF` | `ARM_LO_RF` | 12 | 20 |
| `BallPinLO_RR` | `ARM_LO_RR` | 12 | 20 |
| `BallPinUP_LF` | `ARM_UP_LF` | 12 | 20 |
| `BallPinUP_LR` | `ARM_UP_LR` | 12 | 20 |
| `BallPinUP_RF` | `ARM_UP_RF` | 12 | 20 |
| `BallPinUP_RR` | `ARM_UP_RR` | 12 | 20 |
| `Bonnet centre` | `ROOT` | 14 | 12 |
| `Bonnet dzus buttons` | `ROOT` | 336 | 608 |
| `Bonnet return L` | `ROOT` | 14 | 12 |
| `Bonnet return R` | `ROOT` | 14 | 12 |
| `Bonnet shoulder L` | `ROOT` | 14 | 12 |
| `Bonnet shoulder R` | `ROOT` | 14 | 12 |
| `BrakeCaliper_LF` | `SUSP_LF` | 40 | 76 |
| `BrakeCaliper_LR` | `SUSP_LR` | 40 | 76 |
| `BrakeCaliper_RF` | `SUSP_RF` | 40 | 76 |
| `BrakeCaliper_RR` | `SUSP_RR` | 40 | 76 |
| `BrakeDisc_LF` | `SUSP_LF` | 288 | 576 |
| `BrakeDisc_LR` | `SUSP_LR` | 288 | 576 |
| `BrakeDisc_RF` | `SUSP_RF` | 288 | 576 |
| `BrakeDisc_RR` | `SUSP_RR` | 288 | 576 |
| `CVBellows_LF` | `SHAFT_LF` | 800 | 1,592 |
| `CVBellows_LR` | `SHAFT_LR` | 800 | 1,592 |
| `CVBellows_RF` | `SHAFT_RF` | 800 | 1,592 |
| `CVBellows_RR` | `SHAFT_RR` | 800 | 1,592 |
| `CVClips_LF` | `SHAFT_LF` | 160 | 304 |
| `CVClips_LR` | `SHAFT_LR` | 160 | 304 |
| `CVClips_RF` | `SHAFT_RF` | 160 | 304 |
| `CVClips_RR` | `SHAFT_RR` | 160 | 304 |
| `Cam cover ribs` | `ROOT` | 192 | 360 |
| `Camshaft cover` | `ROOT` | 32 | 60 |
| `Canopy crown` | `ROOT` | 322 | 640 |
| `Canopy retaining screws` | `ROOT` | 2,352 | 4,256 |
| `Chassis cross tubes` | `ROOT` | 196 | 364 |
| `Chassis longerons` | `ROOT` | 896 | 1,784 |
| `Cockpit sail infills` | `ROOT` | 8 | 4 |
| `Coil leads` | `ROOT` | 378 | 744 |
| `CoilWire_LF` | `SPRING_LF` | 1,736 | 3,468 |
| `CoilWire_LR` | `SPRING_LR` | 1,736 | 3,468 |
| `CoilWire_RF` | `SPRING_RF` | 1,736 | 3,468 |
| `CoilWire_RR` | `SPRING_RR` | 1,736 | 3,468 |
| `Coolant hoses` | `ROOT` | 560 | 1,112 |
| `Cowl return flanges` | `ROOT` | 40 | 36 |
| `Crankcase` | `ROOT` | 32 | 60 |
| `Cylinder casting` | `ROOT` | 32 | 60 |
| `Cylinder cooling ribs` | `ROOT` | 128 | 240 |
| `Cylinder head` | `ROOT` | 32 | 60 |
| `DamperCylinder_LF` | `DAMPER_TOP_LF` | 256 | 512 |
| `DamperCylinder_LR` | `DAMPER_TOP_LR` | 256 | 512 |
| `DamperCylinder_RF` | `DAMPER_TOP_RF` | 256 | 512 |
| `DamperCylinder_RR` | `DAMPER_TOP_RR` | 256 | 512 |
| `Differential screws` | `ROOT` | 504 | 912 |
| `Differential side covers` | `ROOT` | 288 | 568 |
| `Drain boss` | `ROOT` | 36 | 68 |
| `Drive shaft collars` | `ROOT` | 144 | 276 |
| `Driveshaft_LF` | `SHAFT_LF` | 32 | 60 |
| `Driveshaft_LR` | `SHAFT_LR` | 32 | 60 |
| `Driveshaft_RF` | `SHAFT_RF` | 32 | 60 |
| `Driveshaft_RR` | `SHAFT_RR` | 32 | 60 |
| `Enclosed prop shaft` | `ROOT` | 32 | 60 |
| `End fence outside L` | `ROOT` | 14 | 12 |
| `End fence outside R` | `ROOT` | 14 | 12 |
| `Engine cover fasteners` | `ROOT` | 168 | 304 |
| `Engine cowl crown L` | `ROOT` | 12 | 10 |
| `Engine cowl crown R` | `ROOT` | 12 | 10 |
| `Engine cowl shoulder L` | `ROOT` | 12 | 10 |
| `Engine cowl shoulder R` | `ROOT` | 12 | 10 |
| `Engine cowl side L` | `ROOT` | 20 | 18 |
| `Engine cowl side R` | `ROOT` | 20 | 18 |
| `Engine cradle pan` | `ROOT` | 32 | 60 |
| `Engine retaining bolts` | `ROOT` | 336 | 608 |
| `Exhaust collector` | `ROOT` | 480 | 956 |
| `Exhaust flanges` | `ROOT` | 120 | 228 |
| `Filler plug` | `ROOT` | 36 | 68 |
| `Fluted headlamp reflectors` | `ROOT` | 864 | 1,536 |
| `Formed windscreen` | `ROOT` | 598 | 1,192 |
| `Front cheek infill L` | `ROOT` | 6 | 4 |
| `Front cheek infill R` | `ROOT` | 6 | 4 |
| `Front diff output flanges` | `ROOT` | 192 | 376 |
| `Front drive casing` | `ROOT` | 32 | 60 |
| `Front nerf bars` | `ROOT` | 1,336 | 2,644 |
| `Front sump guard` | `ROOT` | 260 | 552 |
| `Front tub undertray` | `ROOT` | 16 | 28 |
| `Gear case cap screws` | `ROOT` | 210 | 380 |
| `Gearbox ribs` | `ROOT` | 96 | 180 |
| `Guard fasteners` | `ROOT` | 168 | 304 |
| `Head studs` | `ROOT` | 336 | 608 |
| `Header weld beads` | `ROOT` | 480 | 928 |
| `Headlamp bezels` | `ROOT` | 896 | 1,792 |
| `Headlamp optical glass L` | `ROOT` | 320 | 636 |
| `Headlamp optical glass R` | `ROOT` | 320 | 636 |
| `Headlight lens prisms` | `ROOT` | 3,410 | 6,572 |
| `Hose clips` | `ROOT` | 128 | 240 |
| `HubBearing_LF` | `SUSP_LF` | 176 | 328 |
| `HubBearing_LR` | `SUSP_LR` | 176 | 328 |
| `HubBearing_RF` | `SUSP_RF` | 176 | 328 |
| `HubBearing_RR` | `SUSP_RR` | 176 | 328 |
| `INTERIOR_PLACEHOLDER` | `ROOT` | 32 | 60 |
| `Inlet plenum` | `ROOT` | 32 | 60 |
| `Intake bellows` | `ROOT` | 960 | 1,856 |
| `Intake expanded mesh` | `ROOT` | 1,880 | 3,616 |
| `Intake moulding` | `ROOT` | 56 | 96 |
| `Intake runners` | `ROOT` | 672 | 1,332 |
| `Intake shadow` | `ROOT` | 8 | 6 |
| `Intake throat` | `ROOT` | 16 | 16 |
| `LIGHT_BRAKE_L` | `ROOT` | 32 | 60 |
| `LIGHT_BRAKE_R` | `ROOT` | 32 | 60 |
| `LIGHT_HEAD_L` | `ROOT` | 312 | 524 |
| `LIGHT_HEAD_R` | `ROOT` | 312 | 524 |
| `LIGHT_REVERSE_L` | `ROOT` | 32 | 60 |
| `LIGHT_REVERSE_R` | `ROOT` | 32 | 60 |
| `LIGHT_TAIL_L` | `ROOT` | 32 | 60 |
| `LIGHT_TAIL_R` | `ROOT` | 32 | 60 |
| `Lamp filament caps` | `ROOT` | 80 | 152 |
| `Lamp pivot collars` | `ROOT` | 108 | 208 |
| `Lamp screws` | `ROOT` | 168 | 304 |
| `Lamp stays` | `ROOT` | 272 | 528 |
| `Lens concentric prisms` | `ROOT` | 1,560 | 3,104 |
| `LinkBearings_LF` | `TIEROD_LF` | 240 | 472 |
| `LinkBearings_LR` | `TOELINK_LR` | 240 | 472 |
| `LinkBearings_RF` | `TIEROD_RF` | 240 | 472 |
| `LinkBearings_RR` | `TOELINK_RR` | 240 | 472 |
| `Lower sill tubes` | `ROOT` | 56 | 104 |
| `LowerShockEye_LF` | `DAMPER_ROD_LF` | 120 | 240 |
| `LowerShockEye_LR` | `DAMPER_ROD_LR` | 120 | 240 |
| `LowerShockEye_RF` | `DAMPER_ROD_RF` | 120 | 240 |
| `LowerShockEye_RR` | `DAMPER_ROD_RR` | 120 | 240 |
| `LowerShockPin_LF` | `DAMPER_ROD_LF` | 24 | 44 |
| `LowerShockPin_LR` | `DAMPER_ROD_LR` | 24 | 44 |
| `LowerShockPin_RF` | `DAMPER_ROD_RF` | 24 | 44 |
| `LowerShockPin_RR` | `DAMPER_ROD_RR` | 24 | 44 |
| `LowerSpringSeat_LF` | `DAMPER_ROD_LF` | 320 | 640 |
| `LowerSpringSeat_LR` | `DAMPER_ROD_LR` | 320 | 640 |
| `LowerSpringSeat_RF` | `DAMPER_ROD_RF` | 320 | 640 |
| `LowerSpringSeat_RR` | `DAMPER_ROD_RR` | 320 | 640 |
| `Main roll cage` | `ROOT` | 952 | 1,888 |
| `Mainplane lower skin` | `ROOT` | 16 | 14 |
| `Mainplane upper skin` | `ROOT` | 12 | 10 |
| `Nose chin` | `ROOT` | 6 | 4 |
| `Oil filter` | `ROOT` | 96 | 188 |
| `Outer sill triangulation` | `ROOT` | 616 | 1,216 |
| `PistonRod_LF` | `DAMPER_ROD_LF` | 72 | 140 |
| `PistonRod_LR` | `DAMPER_ROD_LR` | 72 | 140 |
| `PistonRod_RF` | `DAMPER_ROD_RF` | 72 | 140 |
| `PistonRod_RR` | `DAMPER_ROD_RR` | 72 | 140 |
| `PivotClevis_LF` | `ROOT` | 1,008 | 1,976 |
| `PivotClevis_LR` | `ROOT` | 1,008 | 1,976 |
| `PivotClevis_RF` | `ROOT` | 1,008 | 1,976 |
| `PivotClevis_RR` | `ROOT` | 1,008 | 1,976 |
| `PivotFasteners_LF` | `ROOT` | 192 | 336 |
| `PivotFasteners_LR` | `ROOT` | 192 | 336 |
| `PivotFasteners_RF` | `ROOT` | 192 | 336 |
| `PivotFasteners_RR` | `ROOT` | 192 | 336 |
| `Plug boots` | `ROOT` | 108 | 204 |
| `Pressed vent lips` | `ROOT` | 126 | 228 |
| `Pulley hardware` | `ROOT` | 126 | 228 |
| `Quarter glazing -1` | `ROOT` | 390 | 776 |
| `Quarter glazing 1` | `ROOT` | 390 | 776 |
| `Quarter window seals` | `ROOT` | 1,224 | 2,424 |
| `Rear bay tubes` | `ROOT` | 840 | 1,656 |
| `Rear bulkhead diagonals` | `ROOT` | 48 | 88 |
| `Rear nerf bars` | `ROOT` | 1,504 | 2,980 |
| `Rear roof seal` | `ROOT` | 300 | 596 |
| `Rear sump guard` | `ROOT` | 342 | 732 |
| `Rear wing hanger plates` | `ROOT` | 16 | 24 |
| `Remote air intake` | `ROOT` | 480 | 956 |
| `Rolled tailpipe` | `ROOT` | 160 | 256 |
| `Scoop plinth` | `ROOT` | 121 | 238 |
| `Scoop screws` | `ROOT` | 84 | 152 |
| `Scuttle bridge` | `ROOT` | 26 | 24 |
| `Scuttle shelf L` | `ROOT` | 10 | 8 |
| `Scuttle shelf R` | `ROOT` | 10 | 8 |
| `ShockTab_LF` | `ARM_LO_LF` | 232 | 456 |
| `ShockTab_LR` | `ARM_LO_LR` | 232 | 456 |
| `ShockTab_RF` | `ARM_LO_RF` | 232 | 456 |
| `ShockTab_RR` | `ARM_LO_RR` | 232 | 456 |
| `ShockTower_LF` | `ROOT` | 72 | 132 |
| `ShockTower_LR` | `ROOT` | 72 | 132 |
| `ShockTower_RF` | `ROOT` | 72 | 132 |
| `ShockTower_RR` | `ROOT` | 72 | 132 |
| `Side panel joints` | `ROOT` | 60 | 112 |
| `Side shell L` | `ROOT` | 15 | 13 |
| `Side shell R` | `ROOT` | 15 | 13 |
| `Side shell dzus buttons` | `ROOT` | 1,512 | 2,736 |
| `Side shell folded lips` | `ROOT` | 52 | 52 |
| `Side shell inner faces` | `ROOT` | 30 | 26 |
| `Side shell rear returns` | `ROOT` | 24 | 20 |
| `Silencer mounts` | `ROOT` | 160 | 312 |
| `Silencer outlet recess` | `ROOT` | 32 | 30 |
| `Silencer straps` | `ROOT` | 384 | 760 |
| `Sill extractor apertures` | `ROOT` | 24 | 12 |
| `Silver lens scoring` | `ROOT` | 1,160 | 1,856 |
| `Spun lamp buckets` | `ROOT` | 1,152 | 2,172 |
| `Stainless silencer` | `ROOT` | 336 | 668 |
| `SteelRim_LF` | `WHEEL_LF` | 2,416 | 4,864 |
| `SteelRim_LR` | `WHEEL_LR` | 2,416 | 4,864 |
| `SteelRim_RF` | `WHEEL_RF` | 2,416 | 4,864 |
| `SteelRim_RR` | `WHEEL_RR` | 2,416 | 4,864 |
| `Sump guard stay` | `ROOT` | 384 | 752 |
| `Sump stiffening ribs` | `ROOT` | 448 | 880 |
| `Tail lamp backing plates` | `ROOT` | 64 | 120 |
| `Tail lamp castings` | `ROOT` | 64 | 120 |
| `Tail lamp mounts` | `ROOT` | 160 | 312 |
| `Tail light flutes BRAKE_L` | `ROOT` | 521 | 960 |
| `Tail light flutes BRAKE_R` | `ROOT` | 521 | 960 |
| `Tail light flutes REVERSE_L` | `ROOT` | 245 | 432 |
| `Tail light flutes REVERSE_R` | `ROOT` | 245 | 432 |
| `Tail light flutes TAIL_L` | `ROOT` | 613 | 1,136 |
| `Tail light flutes TAIL_R` | `ROOT` | 613 | 1,136 |
| `Three into one headers` | `ROOT` | 1,248 | 2,484 |
| `ToeRod_LF` | `TIEROD_LF` | 98 | 192 |
| `ToeRod_LR` | `TOELINK_LR` | 98 | 192 |
| `ToeRod_RF` | `TIEROD_RF` | 98 | 192 |
| `ToeRod_RR` | `TOELINK_RR` | 98 | 192 |
| `Transaxle casing` | `ROOT` | 32 | 60 |
| `Transaxle inspection cover` | `ROOT` | 54 | 104 |
| `TreadBlocks_LF` | `WHEEL_LF` | 4,116 | 7,632 |
| `TreadBlocks_LR` | `WHEEL_LR` | 4,608 | 8,544 |
| `TreadBlocks_RF` | `WHEEL_RF` | 4,116 | 7,632 |
| `TreadBlocks_RR` | `WHEEL_RR` | 4,608 | 8,544 |
| `Tub underside` | `ROOT` | 32 | 60 |
| `TyreCarcass_LF` | `WHEEL_LF` | 3,408 | 6,816 |
| `TyreCarcass_LR` | `WHEEL_LR` | 3,408 | 6,816 |
| `TyreCarcass_RF` | `WHEEL_RF` | 3,408 | 6,816 |
| `TyreCarcass_RR` | `WHEEL_RR` | 3,408 | 6,816 |
| `UpperMountClevis_LF` | `ROOT` | 192 | 384 |
| `UpperMountClevis_LR` | `ROOT` | 192 | 384 |
| `UpperMountClevis_RF` | `ROOT` | 192 | 384 |
| `UpperMountClevis_RR` | `ROOT` | 192 | 384 |
| `UpperShockEye_LF` | `DAMPER_TOP_LF` | 120 | 240 |
| `UpperShockEye_LR` | `DAMPER_TOP_LR` | 120 | 240 |
| `UpperShockEye_RF` | `DAMPER_TOP_RF` | 120 | 240 |
| `UpperShockEye_RR` | `DAMPER_TOP_RR` | 120 | 240 |
| `UpperShockPin_LF` | `DAMPER_TOP_LF` | 24 | 44 |
| `UpperShockPin_LR` | `DAMPER_TOP_LR` | 24 | 44 |
| `UpperShockPin_RF` | `DAMPER_TOP_RF` | 24 | 44 |
| `UpperShockPin_RR` | `DAMPER_TOP_RR` | 24 | 44 |
| `Upright_LF` | `SUSP_LF` | 360 | 708 |
| `Upright_LR` | `SUSP_LR` | 360 | 708 |
| `Upright_RF` | `SUSP_RF` | 360 | 708 |
| `Upright_RR` | `SUSP_RR` | 360 | 708 |
| `WheelHardware_LF` | `WHEEL_LF` | 144 | 280 |
| `WheelHardware_LR` | `WHEEL_LR` | 144 | 280 |
| `WheelHardware_RF` | `WHEEL_RF` | 144 | 280 |
| `WheelHardware_RR` | `WHEEL_RR` | 144 | 280 |
| `WheelLugNuts_LF` | `WHEEL_LF` | 330 | 620 |
| `WheelLugNuts_LR` | `WHEEL_LR` | 330 | 620 |
| `WheelLugNuts_RF` | `WHEEL_RF` | 330 | 620 |
| `WheelLugNuts_RR` | `WHEEL_RR` | 330 | 620 |
| `Windscreen clamping bands` | `ROOT` | 216 | 208 |
| `Windscreen retaining bead` | `ROOT` | 1,008 | 2,000 |
| `Wing fence edge` | `ROOT` | 56 | 56 |
| `Wing fence liners` | `ROOT` | 28 | 24 |
| `Wing fence screws` | `ROOT` | 420 | 760 |
| `Wing saddle plates` | `ROOT` | 64 | 120 |
| `Wing skin fasteners` | `ROOT` | 252 | 456 |
| `Wing stanchion tubes` | `ROOT` | 112 | 208 |
| `Wing stay bolts` | `ROOT` | 336 | 608 |
| `Wing stay clevises` | `ROOT` | 64 | 120 |
| `WishboneLO_LF` | `ARM_LO_LF` | 320 | 628 |
| `WishboneLO_LR` | `ARM_LO_LR` | 320 | 628 |
| `WishboneLO_RF` | `ARM_LO_RF` | 320 | 628 |
| `WishboneLO_RR` | `ARM_LO_RR` | 320 | 628 |
| `WishboneUP_LF` | `ARM_UP_LF` | 320 | 628 |
| `WishboneUP_LR` | `ARM_UP_LR` | 320 | 628 |
| `WishboneUP_RF` | `ARM_UP_RF` | 320 | 628 |
| `WishboneUP_RR` | `ARM_UP_RR` | 320 | 628 |
