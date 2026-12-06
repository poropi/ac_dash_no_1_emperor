"""この車のために自分で決めた ini の値（Kunos の車の値を写さない物）と、その決め方。

physics.py から呼ぶ。物理の担当が触る値（タイヤ・足まわり・差動・spec.json）とは別の物だけを置く。
どの関数も、spec や physics.gearing の結果を引数で受け取る（physics を import しない。循環を避けるため）。

- セットアップのギア比（setup.ini の [GEARS]・[GEAR_n] と ratios_n.rto）
- LOD の距離（lods.ini）と sounds.ini の係数
"""

# ---------------------------------------------------------------- セットアップのギア比
# AC の決まりの形（Kunos の setup.ini の [GEARS] の注釈「0 gives access to various gears sliders」と、公開されている
# AC の車の setup.ini（GitHub: javirs200/acCar の formula_k、bruinformula/mk12-assetto-sim、ldusoswa/ftruck_mercedeslseries、
# zephyrj/sim-racing-tools の Hewland F3B-200 は段ごとの rto）で確かめた）:
#   [GEARS] USE_GEARSET=0
#   [GEAR_n] RATIOS=<rto> / NAME / POS_X / POS_Y / HELP=HELP_REAR_GEAR
#   rto の各行は「歯数//歯数|比」。セットアップの既定の比は drivetrain.ini の GEAR_n（同じ値を rto に必ず入れる）。
# setup.ini に [GEAR_n] が無いと、AC はセットアップの読み込みの直後に `ERROR: GEAR COULD NOT FIND GEAR_n` を出す（M1〜M5 の試走のログ）。
GEAR_NAMES = ["First Gear", "Second Gear", "Third Gear", "Fourth Gear", "Fifth Gear", "Sixth Gear",
              "Seventh Gear", "Eighth Gear"]
# 各段の候補: 今の比 × STEP^k（k = −SPAN..SPAN）の 7 つ。段ごとに別の rto にする（1 つの rto を全段で共有すると、隣の段の候補と
# 近い値が並んで選びにくい）。STEP 4% は、隣の段との比（今は約 17.6%）の 4 分の 1 弱。両端は今の比の約 ±12.5% で、
# ダートで低めにしたいときに 1〜3 クリックで変えられる幅
STEP = 1.04
SPAN = 3
TEETH = range(11, 41)          # 歯数の表示を探す範囲（小さい側の歯数）。表示だけで、比は右の数を使う


def rto_name(i):
    """i 速（1 始まり）の rto のファイル名。"""
    return "ratios_%d.rto" % i


def _num(v):
    """比を書く形（physics._f と同じ: 有効 6 桁の %g）。drivetrain.ini と 1 文字も同じにするため。"""
    return "%g" % float("%.6g" % v)


def _teeth(r):
    """比 r に最も近い「歯数//歯数」（表示だけ。AC の rto の慣わしの形）。"""
    p = min(TEETH, key=lambda p: (abs(round(r * p) / p - r), p))
    return "%d//%d" % (p, round(r * p))


def gear_candidates(g):
    """1 つの段の候補（3 桁に丸め、大きい順）。真ん中は今の比 g そのもの。"""
    return sorted({round(g * STEP ** k, 3) for k in range(-SPAN, SPAN + 1) if k} | {g}, reverse=True)


def rto_text(g):
    """rto の本文（CRLF。Kunos の rto と同じ改行）。"""
    return "".join("%s|%s\r\n" % (_teeth(r), _num(r)) for r in gear_candidates(g))


def ratio_files(ratios):
    """{ファイル名: 本文}。ratios は drivetrain.ini の GEAR_1..n（physics.gearing の結果）。"""
    return {rto_name(i + 1): rto_text(g) for i, g in enumerate(ratios)}


def gear_setup_sections(n):
    """setup.ini に足す節: [GEARS] と [GEAR_1]〜[GEAR_n]（タブは決まりで GEARS に出る。POS_Y は 1.5 刻みで縦に並べる）。"""
    secs = [("GEARS", [("USE_GEARSET", 0)])]
    for i in range(n):
        secs.append(("GEAR_%d" % (i + 1), [("RATIOS", rto_name(i + 1)), ("NAME", GEAR_NAMES[i]), ("POS_X", 0.5),
                                            ("POS_Y", 1.5 * i), ("HELP", "HELP_REAR_GEAR")]))
    return secs


# ---------------------------------------------------------------- LOD の距離（lods.ini）
# 画面の上で車がどれだけの大きさに見えるかで切り替える。仮定: 縦 1,080 px の画面、縦の画角 60°（cameras.ini の FOV と同じ）。
# 1 ラジアンあたりの画素 = 540 / tan 30° ≈ 935 px。全長 L の車が距離 d で占める画素 ≈ L × 935 / d。
#   A → B: 300 px（画面の高さの約 28%。これより小さいと LOD A の細かい部品（ボルト・縞板の模様・ブロックの溝）が 1〜2 px になる）
#   B → C: 80 px（運転席・ばねの線の太さが 1 px を切る。LOD C・D は運転席を捨て、足まわりを車体に溶接している）
#   C → D: 16 px（車の形が 16 px。LOD D の 6,000 三角形で 1 px あたり数個）
#   D の終わり: 2 px（それより遠いと 1〜2 画素の点で、描かなくても見分けられない）
# 全長は spec（倍率込み）から取るので、車の大きさが変われば距離も比例して変わる。
SCREEN_PX = 1080
VFOV_DEG = 60.0
LOD_PX = (300, 80, 16, 2)


def lod_distances(length_m):
    """[(IN, OUT), ...] を 4 段ぶん（m、整数に丸める）。"""
    import math
    f = SCREEN_PX / 2 / math.tan(math.radians(VFOV_DEG / 2))
    outs = [round(length_m * f / px) for px in LOD_PX]
    return list(zip([0] + outs[:-1], outs))


def cockpit_switch(lods):
    """[COCKPIT_HR] DISTANCE_SWITCH（この距離より遠いと AC は COCKPIT_HR を低解像度の COCKPIT_LR に替える）。
    この車には COCKPIT_LR が無く、LOD B までは運転席を描く（LOD C・D は運転席を捨てる）。替える先が無いので、運転席のある
    最後の LOD（B）の終わりまでは COCKPIT_HR を出す。1 段だけ（M1 の箱）なら、その段の終わり。
    COCKPIT_LR が無いときに AC が遠くで運転席を消すかどうかは確かめていない（ゲームで確かめる）。"""
    return lods[1][2] if len(lods) > 1 else lods[0][2]


# ---------------------------------------------------------------- sounds.ini の係数
# 風・タイヤの転がり・タイヤの鳴き・車体のきしみの音量と音程。音そのものは AC 本体の共通の音で、ここは鳴らし方の係数だけ。
# AC の式は公開されていないので、鍵の名前と Kunos の注釈（「Volume increase for every kmh」「for squared kmh」
# 「Maximum volume reached」「Reference speed (in kmh) for speed variation」）から、次の形とみなして決めた（推定）:
#   音量 = min(SPEED_GAIN_0 × v + SPEED_GAIN_1 × v², VOLUME_GAIN)、音程は PITCH_REFERENCE の速さで 1、PITCH_GAIN が変わり方の大きさ。
# 耳では確かめていない（ゲームで聞いて直す）。
WIND_AT_30 = 0.10        # 30 km/h で風の音量 0.10（窓も風防も無いので、低い速さから少し聞こえる）
WIND_MAX = 0.90          # 最高速で風の音量 0.90（屋根なし・前窓なしのバギー。1.0 は Kunos の注釈で超えてはいけない上限）
ROLL_MAX = 0.85          # タイヤの転がりの音量の上限。ブロックの大きいタイヤは速さに比例して唸る、とみなして 1 次だけ
SKID_ENTRY = 0.60        # 鳴き始めの滑り（大きいほど遅く鳴く）。ブロックタイヤは舗装のタイヤほど鳴かない、とみなして高め
SKID_VOLUME = 0.50
NOMINAL_TYRE_R = 0.30    # 音程 1.0 とみなす乗用車のタイヤの半径（m）。鳴きの音程はタイヤの大きさに反比例、とみなす
SKID_PITCH_GAIN = 0.10   # 大きく柔らかいタイヤなので、滑りで音程があまり上がらない、とみなす
BODY_MIN = 0.15          # 車体のきしみが鳴き始める強さ。管のフレームとむき出しの部品なので、早めに鳴らす
PITCH_GAIN_WIND = 0.25
PITCH_GAIN_ROLL = 0.30


def _fixed(v):
    """有効 3 桁の小数を、指数を使わずに書く（physics._f は 3.59e-05 のように書くが、AC の ini は小数で書くのが慣わし）。"""
    from decimal import Decimal
    return format(Decimal("%.3g" % v), "f")


def sounds_sections(s):
    """sounds.ini の節（physics._ini に渡す形）。s は spec.load() の値（最高速・タイヤ径・リミッター）。"""
    top = s["top_speed_kmh"]
    # 風: 30 km/h で WIND_AT_30、最高速で WIND_MAX になる 2 次式（v に 1 次と 2 次の 2 つの条件から解く）
    a = [[30, 30 ** 2], [top, top ** 2]]
    det = a[0][0] * a[1][1] - a[0][1] * a[1][0]
    g0 = (WIND_AT_30 * a[1][1] - WIND_MAX * a[0][1]) / det
    g1 = (a[0][0] * WIND_MAX - a[1][0] * WIND_AT_30) / det
    r_mean = (s["tyre_diameter_f"] + s["tyre_diameter_r"]) / 4
    return [
        ("SKIDS", [("ENTRY_POINT", SKID_ENTRY), ("MIX_VOLUME", SKID_VOLUME),
                   ("PITCH_BASE", round(NOMINAL_TYRE_R / r_mean, 2)), ("PITCH_GAIN", SKID_PITCH_GAIN)]),
        ("WIND", [("SPEED_GAIN_0", _fixed(g0)), ("SPEED_GAIN_1", _fixed(g1)), ("VOLUME_GAIN", WIND_MAX),
                  ("PITCH_REFERENCE", round(top / 2)), ("PITCH_GAIN", PITCH_GAIN_WIND)]),
        ("TYRE_ROLLING", [("SPEED_GAIN_0", _fixed(ROLL_MAX / top)), ("SPEED_GAIN_1", 0), ("VOLUME_GAIN", ROLL_MAX),
                          ("PITCH_REFERENCE", round(top / 2)), ("PITCH_GAIN", PITCH_GAIN_ROLL)]),
        ("BODY_WORK", [("MIN", BODY_MIN), ("GAIN", 1)]),
        # AC が KEY_NOT_FOUND を出すので書く。MAXGAS=0 で鳴らさない（バックファイアの音の素材が無い）
        ("BACKFIRE", [("MAXGAS", 0.0), ("MINRPM", round(s["limiter_rpm"] * 0.6)), ("MAXRPM", int(s["limiter_rpm"])),
                      ("TRIGGERGAS", 0.9)]),
        ("ENGINE", [("POSITION", "rear")]),
    ]
