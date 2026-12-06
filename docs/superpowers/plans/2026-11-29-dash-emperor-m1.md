# ダッシュ１号エンペラー MOD 実装計画 — M1（箱のバギーで足まわりの動かし方を確かめる）＋ M2〜M5 の枠

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 寸法どおりの箱と 4 輪、仮の足まわり（アーム・ダンパー・ばね・ドライブシャフト）だけのバギーを、四輪駆動の物理一式と一緒にゲーム PC の AC で走らせる。設計書 §5「M1 で先に試すこと」の 5 項目を確かめ、足まわりの部品分けとハードポイント表を確定する。

**Architecture:** バス MOD（`~/Documents/develop/ac_kanachu_bus/`）の道具を写して車名を替えて使う。諸元は `tools/spec.json`、足まわりの取付点は `tools/hardpoints.py` の 1 か所から作り、物理 ini（`WBCAR_*` 等）と Blender の箱のモデル（関節位置）の両方がそこから値を取る。試走はバスの `tools/ac/`（ssh・Lua アプリ）を写し、足まわりを撮るモードを足す。

**Tech Stack:** Python 3（numpy, Pillow, pytest）、Blender 5.2（`/opt/homebrew/bin/blender`、無ければ `paths.BLENDER` の探し方）、ssh/scp でゲーム PC（PowerShell）、CSP の Lua アプリ。

**Spec:** `docs/superpowers/specs/2026-11-29-dash-emperor-design.md`（足まわりの調査は `docs/research/suspension_animation.md`）

## Global Constraints

- 車のフォルダ名 `dash_emperor`、主 kn5 は `dash_emperor.kn5`。完成品は Mac の `build/dash_emperor/` に組み、ゲーム PC には写しを送るだけ。
- 座標: Blender は Z 上・+Y 前・+X 右、原点は前後車軸の中点の真下の地面・車幅の中心。kn5 へは `(x,y,z) = (-bx, bz, by)`（kn5 は +X が車の左）。単位 m。左右は**車の左右**（`_L`・`LF` は車の左）。
- 寸法（ユーザー）: 全長 2.800、全幅 1.550（後輪の外側から外側）、全高 1.400（翼端板の上端）、WB 1.750。
- タイヤ外径（ユーザー決定「画像どおり後ろを大きく」）: 前 0.630、後 0.710。
- 仮定値（spec.json で `"src": "assumption"`）: 車体 520 kg＋運転手 75 kg、重心 前 40%、エンジン 80 kW @8,500・100 N·m @6,500、アイドル 1,200、リミッター 9,000 rpm、シーケンシャル 6 速、四輪駆動 前 40%、ストローク 前 0.280・後 0.300、CD 0.8、ABS なし、最高速の目安 120〜140 km/h。
- 足まわりは AC 本体の `DIR_` 方式（`USE_ANIMATED_SUSPENSIONS=0`、`[GRAPHICS_OFFSETS]` は全部 0）。メッシュは必ずダミーの子にし、メッシュに子を持たせない。`WHEEL_*`・`SUSP_*` は最上位。
- 1 メッシュの頂点は 65,535 以下。
- **ゲーム PC の試走は承認なしでこちらの判断で走らせる**（2026-11-29 ユーザー指示で変更。問題なしと判断できたらユーザーに判断を仰ぐ）。ユーザーがゲーム PC を使っている間は走らせない: `launch.ps1` が何かを変える前に、ユーザーが置く目印 `Documents\emperor-validation\IN_USE`（`IN_USE.txt` など `IN_USE.<拡張子>` も可。ゲーム PC の PowerShell で `ni $HOME\Documents\emperor-validation\IN_USE` で作り、消せば解除）、`acs`、戻っていない前回、キーボード・マウスの最後の操作（既定 10 分。対話セッションの短いスケジュールタスクで `GetLastInputInfo` を読む。ゲームパッドや動画を見ているだけの使い方は数えないので、その場合は IN_USE で止める）、別の試走の `run.lock` を確かめて断る（REFUSED）。`restored-<tag>.txt`・`launchfail-<tag>.txt` が `restored=False` の前回は戻っていない扱い（`backup-<tag>` から戻すまで断る。記録だけ消しても解けない。今の ini が正しい場合に `backup-<tag>` を `kept-backup-<tag>` に改名して解くのはユーザーだけが決めること。エージェントはしない）。`run.lock` を作れたのにタグを書けなければ消してから断る。IN_USE と `acs` は見張りのタスクを登録する直前にもう一度確かめる（REFUSED LATE。変えた ini は戻す）。見張りは watching ファイルを書く前（AC を起動する前）に `<tag>.complete`・`run.lock` の持ち主・IN_USE・`acs` を確かめ、当たれば `skipped-<tag>.txt` だけ書いて何も触らずに抜ける（起動側はそれを見て REFUSED LATE で断り、ini を戻す）。起動の失敗の catch は `.complete` を最初に書く。戻しの finally も `run.lock` が自分のタグのときだけ acs を閉じて ini を書き戻す。`race.ini` には `[REMOTE] ACTIVE=0` を入れる。`race.ini`・`video.ini` を控えて戻し、入れた Lua アプリを片付ける。`content\cars\dash_emperor` 以外の車・コースに書き込まない。
- 外部から借りる物（M1 の仮の音）は `refs/borrowed/` に置き、git に入れない。
- ロゴ・キャラクターマーク・車名の文字は入れない。

## Review Focus

1. **`DIR_` の向く軸を左右で取り違える**（左で合っても右で鏡写しになる）— Task 3 で 4 輪すべてに +X 版と −X 版の両方の試験棒を付け、Task 7 の 1 本目で 4 輪とも撮る。
2. **後輪が大きいせいで静止時に車体が前に傾く／沈む**（前後の車軸の高さの差 0.040 m を車高で補っていない）— Task 4 で静止時の車体の床の高さが前後で ±0.010 m 以内になることをテストする。
3. **中身の無い `DIR_` ダミーが書き出しで消える**（Blender の空で子が無い物を書き出しが落とす）— Task 3 のテストで、kn5 に `DIR_` ノードが全部あることを数える。
4. **四輪駆動で前後の回転差が出て、直進で車体が跳ねる・失速する**（前後の径が違うのにセンターデフを固くした）— Task 4 で中央の差動のロックが弱い値であることをテストし、Task 7 の drag400 で 0→100 km/h の速度記録に段差が無いことを見る。
5. **ゲーム PC の設定を壊す**（race.ini を戻し忘れ、Lua アプリが残る）— Task 6 の道具はバスの戻し処理（SHA256 照合）をそのまま使い、Task 7 の各回の後に `restored-*.txt` を確かめる。

---

### Task 1: 道具の土台（バス MOD から写す）

**Files:**
- Create: `tools/kn5io.py`・`tools/kn5_axes.py`・`tools/ksanim.py`・`tools/textures.py`・`tools/blend_to_kn5.py`・`tools/acd.py`・`tools/materials.json`（`~/Documents/develop/ac_kanachu_bus/tools/` の写し。各ファイルの先頭に出典の 1 行）
- Create: `tools/paths.py`（`CAR_NAME = "dash_emperor"`、ほかはバスと同じ）
- Create: `pyproject.toml`（`[tool.pytest.ini_options] testpaths = ["tests"]`、`pythonpath = ["tools", "tools/ac"]`）
- Create: `tests/test_kn5io.py`・`tests/test_ksanim.py`・`tests/test_kn5_axes.py`（バスの同名テストの写し。車名に依るところだけ直す。使う `tests/fixtures/` の物も写す）
- Create: `tools/ac/local.env`（バスの `tools/ac/local.env` の写し。ゲーム PC の ssh ホスト名。Task 4・5 がゲーム PC からファイルを読むのに使う）
- Modify: `.gitignore`（`refs/borrowed/`・`export/`・`tools/ac/local.env` を足す）

**Interfaces:**
- Produces: `kn5io.read(path) -> Kn5`、`kn5io.write(k, path)`、`kn5io.walk(node)`、`ksanim.read/write`、`textures.make_default_textures(out_dir)`、`paths.WORK/BUILD/BLENDER/CAR_NAME`

- [ ] **Step 1: 写して、`paths.py` の車名だけを `dash_emperor` にする。** `materials.json` は Task 3 で足すマテリアル（`frame_black`・`damper_yellow`・`chrome`・`probe_red`・`probe_blue`）を同じ書式で加える。
- [ ] **Step 2: テストを回す** — Run: `python3 -m pytest -q` / Expected: 写したテストが全部 PASS
- [ ] **Step 3: コミット** — `git add tools tests pyproject.toml && git commit -m "道具の土台をバス MOD から写す"`

### Task 2: 諸元とハードポイント表

**Files:**
- Create: `tools/spec.json`（`{"<key>": {"v": 値, "src": "user" | "image" | "assumption"}}`）、`tools/spec.py`（バスの `load()` と、この車の `derived()`）
- Create: `tools/hardpoints.py`
- Create: `docs/research/measurements.md`（画像から測った値と測り方）
- Test: `tests/test_spec.py`・`tests/test_hardpoints.py`

**Interfaces:**
- Produces: `spec.load() -> dict[str, float|str]`、`spec.derived(s) -> {"r_f", "r_r", "axle_y_f", "axle_y_r", "wheel_z_f", "wheel_z_r"}`（Blender 座標。`axle_y_f = +WB/2`、`wheel_z_* = 半径`）
- Produces: `hardpoints.table(s) -> dict[str, dict[str, tuple[float,float,float]]]` — 外側のキーは `"LF","RF","LR","RR"`、内側のキーは `ARM_UP_IN_F`・`ARM_UP_IN_R`（車体側の前後 2 点）・`ARM_UP_OUT`（球関節）・`ARM_LO_IN_F`・`ARM_LO_IN_R`・`ARM_LO_OUT`・`DAMPER_TOP`・`DAMPER_BOT`・`SHAFT_IN`・`SHAFT_OUT`・`TIEROD_IN`・`TIEROD_OUT`（後輪はトーリンク）。値は **Blender の世界座標**（車の右が +X）。
- Produces: `hardpoints.to_ac(table, wheel) -> dict[str, tuple]` — `suspensions.ini` 用に、車輪中心からの相対・x は内向き正・y 上・z 前に直したもの（バスの `front_dwb_points` と同じ流儀）。**キーは AC の名前**: `ARM_UP_IN_F→WBCAR_TOP_FRONT`・`ARM_UP_IN_R→WBCAR_TOP_REAR`・`ARM_LO_IN_F→WBCAR_BOTTOM_FRONT`・`ARM_LO_IN_R→WBCAR_BOTTOM_REAR`・`ARM_UP_OUT→WBTYRE_TOP`・`ARM_LO_OUT→WBTYRE_BOTTOM`・`TIEROD_IN→WBCAR_STEER`・`TIEROD_OUT→WBTYRE_STEER`（後輪のトーリンクも `TIEROD_*` のキーで持つ）。

- [ ] **Step 1: 画像から測る。** `refs/concept/side_left.png` で前後の車軸間（px）を WB 1.750 m の物差しにして、最低地上高（フレームの下端〜地面）、ホイールの直径、前後の車軸の高さの差を測る。`rear.png` で後輪の外側から外側を 1.550 m の物差しにして、後輪の幅を測る。測った px・換算値・測った場所を `docs/research/measurements.md` に書く。目安（設計書とレビューで出た値）: 地上高 約 0.22、ホイール直径 約 0.36（14 インチ）、後ろの車軸が約 0.04〜0.09 高い。
- [ ] **Step 2: `spec.json` を書く。** ユーザーの値（寸法・タイヤ外径）は `"src": "user"`、Step 1 の値は `"image"`、Global Constraints の仮定値は `"assumption"`。前輪の幅 0.20・後輪の幅は Step 1 の値（無ければ 0.25）、**前後のトレッド = 1.550 − 後輪の幅**（前も同じ値。正面の画像は遠近で前後の比べようがないので仮定。M2 の照合で直す）。
- [ ] **Step 3: ハードポイントのテストを書く**（`tests/test_hardpoints.py`）

```python
def test_left_right_mirror():          # RF は LF の x を符号反転しただけ
def test_arms_level_at_rest():         # 上下アームの内外の z の差が 0.02 m 以内
def test_ball_joints_inside_wheel():   # 球関節の |x| が トレッド/2 − 0.05 以下、内側ピボットの |x| ≥ 0.18
def test_no_inversion_over_travel():   # 車輪がストローク（前 0.280 後 0.300）の上下端に動いても、下アームの角度が ±40° 以内
def test_damper_stroke_covers_travel():# |DAMPER_TOP − DAMPER_BOT| の変化（上下端の差）≤ 取付長の 0.45 倍（ロッドが抜けない）
def test_to_ac_inward_positive():      # to_ac の ARM_*_IN の x が正（内向き）、y は車輪中心からの相対
```

- [ ] **Step 4: 失敗を確かめる** — Run: `python3 -m pytest tests/test_hardpoints.py -q` / Expected: FAIL（`hardpoints` が無い）
- [ ] **Step 5: `hardpoints.table(s)` を書く。** 初期値（すべて仮定。ここで決める）: 内側ピボットの |x| は前 0.22・後 0.28、前後の 2 点は車軸の位置 ±0.15。下アームの高さは車輪中心 −0.10、上は +0.12、静止時に水平。球関節の |x| はトレッド/2 − 0.10。ダンパーの上は |x| = 0.30・車輪中心 +0.45（前）／+0.50（後）、下は下アームの内側から 70% の点。シャフトは内側 |x| = 0.15・外側は車輪中心の |x| − 0.08、どちらも車輪中心の高さ。タイロッドの内側は |x| = 0.20・車軸の 0.12 後ろ。
- [ ] **Step 6: テストを通す** — Run: `python3 -m pytest tests/test_spec.py tests/test_hardpoints.py -q` / Expected: PASS
- [ ] **Step 7: コミット** — `git commit -m "諸元とハードポイント表"`

### Task 3: 箱のバギーと足まわりの試験棒（Blender）

**Files:**
- Create: `blender/m1_box_buggy.py`（`blender -b --python blender/m1_box_buggy.py -- --out X.blend`）
- Create: `blender/m1_collider.py`（箱の当たり判定。バスの同名の写しを寸法だけ替える）
- Test: `tests/test_m1_model.py`

**Interfaces:**
- Consumes: `spec.load/derived`、`hardpoints.table`
- Produces: `blender/m1_box.blend`（`ROOT` の下にすべて）。kn5 のノード名は下のとおり。

**ノード（4 輪それぞれ。`<w>` = LF・RF・LR・RR）:**
- `WHEEL_<w>`（タイヤとホイールの円柱）、`SUSP_<w>`（小さな箱＝アップライト）、ともに最上位、車輪中心。
- 試験 1（向く軸）: `PROBE_PX_<w>`（車体側のピボット＝`ARM_LO_IN` の中点に原点、メッシュはローカル +X 向きに 0.3 m の棒、マテリアル `probe_red`）と `PROBE_NX_<w>`（同じ原点、−X 向きの棒、`probe_blue`）。向ける先は `DIR_PROBE_PX_<w>`・`DIR_PROBE_NX_<w>`（どちらも `SUSP_<w>` の子で、`ARM_LO_OUT` の位置）。
- 本命の部品（設計書 §5 の表の名前）: `ARM_UP_<w>`・`ARM_LO_<w>`・`DAMPER_TOP_<w>`・`DAMPER_ROD_<w>`・`SPRING_<w>`・`SHAFT_<w>`・`TIEROD_<w>`（前）／`TOELINK_<w>`（後）、それぞれの `DIR_*`。棒の向きは X を軸にした +X 版で作る（試験 1 の結果で Task 8 に向きを直す）。
- 試験 2（連鎖）: **左（LF・LR）**は `DIR_DAMPER_TOP_<w>` と `DAMPER_ROD_<w>` を `ARM_LO_<w>` の子に置く（連鎖あり）。**右（RF・RR）**はどちらも `SUSP_<w>` の子に置く（連鎖なし）。
- 試験 3（ばね）: `SPRING_<w>` は `DAMPER_TOP_<w>` の子。**`SPRING_<w>` のローカル Y をダンパーの軸（上の取付から下の取付へ）にそろえる**（Task 5 の ksanim が Y のスケールで縮めるため）。縮みは Task 5 の CSP 設定で付ける。
- 車体: 全長 2.80・幅 0.90・高さ 0.60 の箱を地上高の上に置き、翼端板の高さ 1.40 の目印の板を後ろに 1 枚。

- [ ] **Step 1: テストを書く**（`tests/test_m1_model.py`。Blender が無ければ skip。書き出しはバスと同じ `blend_to_kn5.py`）

```python
def test_wheels_at_axles():          # WHEEL_* の位置が (±track/2, ±WB/2, r_f|r_r) を kn5 座標に直した値と 1 mm 以内
def test_all_dir_nodes_exported():   # kn5 に DIR_ で始まるノードが 32（各輪 PROBE×2＋ARM_UP・ARM_LO・DAMPER_TOP・DAMPER_ROD・SHAFT・TIEROD|TOELINK の 6）
def test_dir_targets_at_hardpoints():# DIR_ARM_LO_<w> の世界位置 = hardpoints の ARM_LO_OUT（1 mm 以内）
def test_chain_left_only():          # DIR_DAMPER_TOP_LF と DAMPER_ROD_LF の親は ARM_LO_LF、RF の同じ 2 つの親は SUSP_RF（LR・RR も同じ）
def test_no_mesh_children():         # メッシュのノードに子が無い
def test_top_level_wheels():         # WHEEL_*・SUSP_* の親は kn5 の根
```

- [ ] **Step 2: 失敗を確かめる** — Run: `python3 -m pytest tests/test_m1_model.py -q` / Expected: FAIL
- [ ] **Step 3: `m1_box_buggy.py` を書いて `blender/m1_box.blend` を作る。** 中身の無い `DIR_` の空が書き出しで消えるなら、`blend_to_kn5.py` 側で空のダミーも書くよう直す（テスト 2 が見る）。
- [ ] **Step 4: テストを通す** — Expected: PASS
- [ ] **Step 5: コミット** — `git commit -m "箱のバギーと足まわりの試験棒"`

### Task 4: 物理 ini 一式（四輪駆動・前後で径の違うタイヤ・DWB）

**Files:**
- Create: `tools/physics.py`（バスの `physics.py` を写し、下の点を書き直す）
- Test: `tests/test_physics.py`

**Interfaces:**
- Consumes: `spec.load/derived`、`hardpoints.table/to_ac`
- Produces: `physics.build(out_dir)` — `data/` 一式（car.ini・suspensions.ini・tyres.ini・drivetrain.ini・engine.ini・power.lut ほか、バスと同じファイルの組）

**バスから変えるところ:**
- `suspensions.ini`: 前後とも `TYPE=DWB`。取付点は `hardpoints.to_ac` の値（**表から取る。ここで値を作らない**）。`[GRAPHICS_OFFSETS]` は全部 0。`BUMPSTOP_UP/DN` はストロークから。
- `tyres.ini`: `[FRONT] RADIUS=0.315`・`[REAR] RADIUS=0.355`、`RIM_RADIUS` は `measurements.md` のホイール径（14 インチなら (14+1)/2 インチ ＝ 0.1905）、幅は spec。
- `drivetrain.ini`: `TYPE=AWD`。**キーの並びはゲーム PC の Kunos の AWD 車（例 `ks_audi_sport_quattro`）の data.acd を `tools/acd.py` で展開して写す**（推測で書かない）。前の配分 0.40、センターデフは弱いロック（POWER・COAST ≤ 0.2、PRELOAD 0）。
- `engine.ini`／`power.lut`: Global Constraints の値。`car.ini` の `[GRAPHICS] USE_ANIMATED_SUSPENSIONS=0`。
- `car.ini` の車高: 静止時に車体の床（箱の底）が前後で同じ高さ（地上高 ±0.010）になるよう、前後の BASEY を決める。

- [ ] **Step 1: テストを書く**

```python
def test_wbcar_from_hardpoints():     # suspensions.ini の WBCAR_*／WBTYRE_* が hardpoints.to_ac と一致
def test_radii():                     # FRONT RADIUS 0.315、REAR 0.355
def test_awd_front_share():           # drivetrain.ini の TRACTION TYPE=AWD、前の配分 0.40
def test_centre_diff_loose():         # センターデフの POWER・COAST ≤ 0.2、PRELOAD 0
def test_level_at_rest():             # 静止時の床の高さ 前と後の差 ≤ 0.010、どちらも地上高 ±0.010
def test_limiter_and_shift():         # LIMITER 9000、AUTO_SHIFTER の UP < 9000、DOWN > 1200
def test_graphics_offsets_zero():     # GRAPHICS_OFFSETS の 8 キーが 0
def test_no_animated_suspension():    # car.ini GRAPHICS USE_ANIMATED_SUSPENSIONS=0
```

- [ ] **Step 2: 失敗を確かめる** — Expected: FAIL
- [ ] **Step 3: `physics.build` を書く**（ギア比は 6 速・最高速 130 km/h を 8,500 rpm で迎える最終比、1 速は 0→発進で 30% 勾配を登れる比から決める。決めた式は関数の docstring に書く）
- [ ] **Step 4: テストを通す** — Expected: PASS
- [ ] **Step 5: コミット** — `git commit -m "物理 ini 一式（AWD・前後異径・DWB）"`

### Task 5: 組み立てと検査（ばねを縮める CSP 設定、仮の音・UI を含む）

**Files:**
- Create: `tools/assemble.py`・`tools/validate.py`・`tools/ui.py`（バスの写しを車名・中身だけ替える。運転手・スキン 2 種・行先表示・灯火はこの段階では作らない）
- Create: `tools/csp.py`（`extension/ext_config.ini` を書く）
- Test: `tests/test_assemble.py`・`tests/test_validate_unit.py`・`tests/test_csp.py`

**Interfaces:**
- Consumes: Task 1〜4 の全部
- Produces: `python3 tools/assemble.py --model box` → `build/dash_emperor/`。`python3 tools/validate.py --box` → 問題のリスト（空で合格）。`csp.ext_config() -> str`

- [ ] **Step 1: テストを書く**

```python
def test_box_build_has_required_files():  # validate(--box) が空
def test_spring_animations():             # ext_config に [ANIMATION_0]〜[ANIMATION_3] の 4 つ、FILE=spring_<w>.ksanim、INPUT=SUSP_TRAVEL、INPUT_SELECTOR が LF=0 RF=1 LR=2 RR=3
def test_spring_ksanim_exists():          # animations/spring_<w>.ksanim が 4 つ、2 コマ（伸び切り Y=1.0、縮み切り Y=(取付長−ストローク×レバー比)/取付長）
def test_wheels_open():                   # ext_config に [WHEEL_LF, WHEEL_RF, WHEEL_LR, WHEEL_RR] IS_OPEN=1
```

- [ ] **Step 2: 失敗を確かめる** — Expected: FAIL
- [ ] **Step 3: 書く。** ばねの ksanim は `ksanim.write` で作る（`SPRING_<w>` ノード、Y のスケールだけ変える）。`[ANIMATION_...]` のキーは CSP wiki「Cars – Animations」と「Instruments inputs」のとおり（`docs/research/suspension_animation.md` §2）。仮の音はゲーム PC の Kunos 車から 1 台借りて `refs/borrowed/` に置く（高回転の小排気量の車を選ぶ。どれにしたかを `docs/research/measurements.md` に追記）。
- [ ] **Step 4: テストを通す** — Expected: PASS
- [ ] **Step 5: コミット** — `git commit -m "箱のバギーの組み立てと検査"`

### Task 6: ゲーム PC で走らせて足まわりを撮る仕組み

**Files:**
- Create: `tools/ac/run.sh`・`tools/ac/launch.ps1`・`tools/ac/summarize.py`・`tools/ac/EmperorProbe/`（バスの `tools/ac/` と `KanachuProbe` の写し。名前・車名・ゲーム PC の作業フォルダ `Documents\emperor-validation` を替える）
- Create: `tools/ac/local.env`（バスのものを写す。git に入れない）
- Test: `tests/test_summarize.py`

**Interfaces:**
- Produces: `tools/ac/run.sh <track> <layout> <mode> [秒]`。mode は `drive`・`accel`・`circle` に加えて **`susp`**。記録は `export/ac/<tag>/`。

**`susp` モードで Lua アプリがすること:**
1. 止まった状態、ハンドルいっぱいの低速の円（車体が傾いて外側が縮む）、強いブレーキ（前が縮む）の 3 つの状態で、**4 輪それぞれの横から車輪に寄せた固定カメラ**で撮る（12 枚＋車全体の斜め 3 枚）。
2. 撮った瞬間の 4 輪の `SUSP_TRAVEL` と車速を CSV に書く。
3. 終わったら、バスと同じく設定を戻し、Lua アプリを片付ける。

- [ ] **Step 1: `summarize.py` のテストを写し、`susp` の CSV（列 `t,state,wheel,susp_travel,kmh`）を読む関数 `susp_rows(path) -> list[dict]` のテストを足す**
- [ ] **Step 2: 失敗を確かめる → 書く → 通す**（Lua 側はゲームでしか試せないので、Mac では `luac -p` が使えれば構文だけ確かめる）
- [ ] **Step 3: コミット** — `git commit -m "ゲーム PC の試走と足まわりの撮影"`（`local.env` は入れない）

### Task 7: M1 の試走（こちらの判断で走らせる）

試走はこちらの判断で走らせる（2026-11-29 ユーザー指示で、1 本ずつの承認は不要になった。1・2 本目は承認を取って走らせた）。問題なしと判断できた段階でユーザーに判断を仰ぐ。

- [ ] **Step 1: 1 本目 — `drift` で `susp` モード**。確かめること: 設計書 §5 の 1（4 輪の `PROBE_PX`（赤）と `PROBE_NX`（青）のどちらが球関節に届くか）、2（左＝連鎖あり、右＝連鎖なしのダンパーの見え方）、3（ばねが縮むか）、4（前のシャフトが付いて動くか）、§8 の 1・2（ログのエラー、2 秒で揺れが収まる）。
- [ ] **Step 2: 撮れた 15 枚を並べた比較画像を作り、項目ごとに「動いた／外れた／止まった」を `docs/progress/m1_report.md` に書く。** 画像を見ずに書かない。
- [ ] **Step 3: 結果で決める** — 向く軸の符号（左右で同じか）、ダンパーの下側の親（`ARM_LO` か `SUSP`）、ばねの方法（CSP で効いたか、だめなら Lua を試す 1 本を追加で頼む）。設計書 §5 の表を確定した値に直す。
- [ ] **Step 4: 2 本目 — `ks_drag` の `drag400` で `accel`、続けて 3 本目 — `yabitsu` の `s1_up` で `drive` 80 秒**。§8 の 3・5（ひっくり返らない、リミッター、最高速 120〜140 km/h、速度の記録に段差が無い）。外れたらエンジン曲線・ギア比・ばねを直して測り直す（1 項目 3 回まで）。
- [ ] **Step 5: リプレイ（§5 の 5）** — Lua でリプレイを再生して撮れるかを調べる。撮れなければ `m1_report.md` に「未確認」と書き、M2 の試走で見る項目に回す。
- [ ] **Step 6: コミットと記録** — `git commit -m "M1 の試走結果と足まわりの確定"`。Obsidian の `Knowledge/Gaming/ac-exposed-suspension-dir.md` に、試して分かったこと（軸の符号・連鎖・ばね）を書き足す。

### Task 8: astra に渡すハードポイント表と M2 の依頼文

**Files:**
- Create: `design/hardpoints.json`（`hardpoints.table` の書き出し。Blender の世界座標）と `design/hardpoints.png`（上・横・前から見た点の図）
- Create: `design/requests/01_exterior.md`

- [ ] **Step 1: `python3 tools/hardpoints.py --out design/` で json と図を書く**（図は matplotlib。各点に名前を付ける）
- [ ] **Step 2: 依頼文を書く。** 設計書 §3「受け渡しの決まり」と、Task 7 で確定した §5 の部品分け（ノード名・親・原点・向く軸の符号）・ハードポイント表をそのまま入れる。完成イメージ 5 枚は `-i` で渡す。左右は車の左右で書く。
- [ ] **Step 3: コミット** — `git commit -m "M2 の依頼文とハードポイント表"`。依頼文はユーザーに見せず、そのまま astra に出してよい（設計書 §3 の決まり）。

## M2〜M5 の枠（各マイルストーンに入るときに、このファイルへ詳しい手順を書き足す）

- **M2 以降の決まり**: `docs/progress/` に入れる試走の画像は JPEG にし、幅 1600 px 以下に縮めて git に入れる（M1 の PNG はそのまま。履歴は書き換えない）。
- **M2 外装**: astra の D1 を受け取り → 規約の自動検査（ノード名・マテリアル名・三角形数・ハードポイントとの一致 1 mm）→ 5 枚と同じ視点の照合画像 → 直しの依頼（3 回まで）→ kn5 書き出し・LOD・当たり判定 → 試走（こちらの判断で走らせる）で §8 の 4・6。終わりに照合画像をユーザーに見せる。
  M1 の最終レビューで「M2 以降でよい」とした項目（`.superpowers/` は git に入らないので、ここに写す）:
  - `validate.py` に足す検査: `X` と `DIR_X` の対がそろっている、ダンパーの連鎖の親（4 輪とも `ARM_LO_<w>`）、マテリアル名が materials.json の一覧の中、関節位置がハードポイント表と 1 mm 以内
  - ばねの下端の合わせ（M1 の 3 本目で下端が下のばね受けに届かず、ずれが状態で変わった。CSP の LUT かばねの長さの基準を直す）
  - リプレイでアーム・ばねが崩れないか（設計書 §5 の 5、M1 で未確認）
  - ハンドルいっぱいでタイヤ・リムが前のダンパーに刺さらないか、ゲームで見る（計算では 22° ですき間 0.021 m）
  - `PACKER_RANGE` は計算の静的たわみ 0.110 m を使っているが、試走の静止の travel は 前 0.116・後 0.112。どちらの物差しに合わせるか決める
  - `summarize.py` は `c.position` を重心、Lua はモデルの原点とみなしている食い違い（どちらかにそろえる）。susp の CSV に写真の無い行が残りうる（log の saved と突き合わせる）
- **M3 運転席**: astra の D2 → cockpit.png と照合 → `STEER_HR`・`ARROW_RPM` をつなぐ（`kn5_axes.py`）→ 試走（こちらの判断）。
- **M4 塗装・UI・灯火・音**: astra の D3・D4 → スキン・UI → 灯火（`lights.ini`・ext_config）→ 音（Pixabay と AC の音の SDK。バスの `fmod_build.py`）→ 試走（こちらの判断）。終わりに塗装の照合画像をユーザーに見せる。
  - **借り物を外す**: いまの zip には Kunos の物が入っている（仮のエンジン音: `ks_mazda_mx5_nd` の bank から作った `sfx/dash_emperor.bank` とゲーム本体の GUIDs.txt から作った `sfx/GUIDs.txt`／運転手の 3 点: `data/driver3d.ini`・`driver_base_pos.knh`・`animations/steer.ksanim`）。配布するなら、その前に全部外すか自作に替える（設計書 §9）。
- **M5 最終照合**: 設計書 §8 を全部確かめ、§9 を書き切る。

## M2 の手順（2026-11-29 追記。astra の外装 1 回目 `design/exterior/dash_emperor_exterior.blend`（4577102）は M1 のハードポイント表どおり。ユーザー指示により、デザインは決まったものとして作り変えずに進める）

（追記 2026-11-29: M2 の照合画像を見せたあと、ユーザーが 4 点（ばねの端・前のダンパーの高さ・塗装の色・後部の覆い）を直すと決めた。依頼 01b で直した。）

### Task M2-1: 外装をゲームに取り込む（書き出し・規約の検査・LOD・当たり判定・組み立て）

**Files:** `tools/prepare_blend.py`（バス MOD の同名を写して外装用に）、`tools/validate.py`（検査を足す）、`tools/assemble.py`（`--model exterior` を既定に）、`blender/collider_from_exterior.py` か同等、`tests/test_exterior_export.py`

- 外装の .blend を書き出し用に整える（モディファイア適用、ROOT の外の物を消す、マルチマテリアルの分割、パックされた画像を DDS に）。kn5 へ書き出す。
- 規約の検査（validate と tests）: 全ての `X` に `DIR_X` がある／4 輪とも `DIR_DAMPER_TOP_<w>`・`DAMPER_ROD_<w>` の親が `ARM_LO_<w>`／静止で各部品の kn5 ローカル +X が `DIR_` を向く（内積 > 0.99）／関節位置が `design/hardpoints.json` と 1 mm 以内／`WHEEL_*`・`SUSP_*` が根の直下／メッシュに子が無い／マテリアル名が materials.json にある／1 メッシュの頂点 ≤ 65,535／ばねの kn5 ローカル Y が上→下。
- LOD B/C/D（目安 8 万・2.5 万・6 千三角形。B は A と同じダミーの名前と階層、C・D はアームとばねを車体に溶接してよい）と当たり判定を外装から作る。
- `python3 tools/assemble.py`（外装）と `python3 tools/validate.py` が通る。ばねの ksanim・CSP の設定は外装の SPRING_<w> の静止の行列から作り直す。

### Task M2-2: ゲームで確かめる（承認不要、こちらの判断で走らせる）

- `susp`（力をかける方式）で足まわりを撮る: 全部品が外れない・タイヤとダンパーやアームが刺さらない（ロック ±22°）・ちらつき無し。
- `drive`（峠 80 秒）と `accel`（drag400）で物理が M1 と変わらない。
- 画像は JPEG・幅 1600 px 以下で `docs/progress/` に置き、`m2_report.md` に結果を書く。

### M2 の終わり
- 完成イメージとの比較画像（4 視点）と、ゲームの写真、気づいた違いの一覧（ダンパーの高さ・塗装の色の濃さ・横から見た後部の覆いとスクープ ほか）をユーザーに見せて判断を仰ぐ。こちらからデザインを作り変えない。
