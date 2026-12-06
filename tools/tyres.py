#!/usr/bin/env python3
"""ダート用のタイヤ（tyres.ini と摩耗・温度の lut）。2026-11-30 M5、配布のために自作の値へ作り直した。

前の版は神奈中バス MOD（その元は他の作者の HT81S MOD）から来た型で、形を決める係数 46 値が Kunos の ks_mazda_mx5_nd の
Street タイヤと同じ、摩耗・温度の lut も Kunos の 2 台と同じ数だった。ここでは Kunos・HT81S の値を写さず、倍率で伸ばしもしない。
値は「この車の寸法・荷重から計算した物」と「狙いの向きから置いた仮定」に分け、下の表 KEYS に 1 鍵ずつ書く。
Kunos の 2 台（refs/borrowed、読むだけ）と一致する値・lut の行が無いことは tests/test_tyres.py が確かめる。

## 路面の扱い（AC と CSP。2026-11-30 に調べた）
- 路面ごとの摩擦はコースの surfaces.ini の FRICTION（と DAMPING・DIRT_ADDITIVE）が決める。車の側にダート専用の摩擦の鍵は無い。
  タイヤの摩擦（DX_REF・DY_REF）に路面の FRICTION が掛かる、とみなしている（AC の式は公開されていない）。
- CSP（Custom Shaders Patch）の tyres.ini の TYPE_HINT（出典: CSP の wiki「Cars – Tyre Types」）:
  GRAVEL はオフロードのタイヤ（CSP 0.2.4-preview1 から）。GRAVEL のタイヤがある回は SurfacesFX が有効になり、コースが路面の種類を
  書いていなければ CSP が FRICTION・DIRT_ADDITIVE・WAV から推す（wiki「Tracks – Surface tweaks」: DIRT_ADDITIVE ≥ 0.7、または
  ≥ 0.3 で FRICTION < 0.9 か WAV が grass・gravel・sand）。砂の物理も変わる（0.2.8 より前は芝も）。TYPE_HINT が無いと CSP は
  タイヤの名前から種類を推し、外れると雨で滑りやすいスリック扱いになる。CSP が無ければ AC は知らない鍵として読み飛ばす（推測）。
  SurfacesFX が砂利の上で何をどれだけ変えるかは、wiki に書かれていない（未確認）。
- コンパウンドはダート 1 種だけにする。理由: (1) 実車のバギーは同じブロックタイヤで舗装も走る。舗装での違いは路面の FRICTION が出す。
  (2) 2 種にすると、値・根拠・Kunos との照合・ゲームでの確かめが 2 倍になるのに、舗装用の性格を確かめる資料（意味の分かる鍵）が
  ダート用と同じしか無い。(3) TYPE_HINT はコンパウンドごとで、舗装用（TREADED）を足すと雨の扱いも変わり、確かめる組が増える。

## 鍵の意味の出どころ
- 「注記」: Kunos の tyres.ini に書かれた注釈（AC の公式の文書は無い）。例: FLEX「the bigger the added slipangle with load」、
  DCAMBER「D=D*(1.0 - (camberRAD*DCAMBER_0 + camberRAD^2 * DCAMBER_1))」、FRICTION_LIMIT_ANGLE「Slip angle peak」、
  RADIUS_ANGULAR_K「Radius grows of MILLIMITERS ... RADIUS_ANGULAR_K * angularVelocity in rad/s」、PRESSURE_* と熱の各鍵。
- 「CSP」: CSP の wiki（TYPE_HINT。FALLOFF_LEVEL・FALLOFF_SPEED は温度の lut で動かせる鍵として出てくるだけで、意味は書いていない）。
- 「通説」: 掲示板などの説明で、一次資料で確かめていない（DX_REF・DY_REF = 基準荷重 FZ0 での摩擦係数、LS_EXP = 荷重の感度の指数）。
- 「未確認」: 意味を資料で確かめられなかった鍵。狙いは載せず、値は仮置き（Kunos の値とは別の数）。ゲームで変だったら最初に疑う。
"""
import math

INCH = 0.0254

# ---------------------------------------------------------------- 計算に使う仮定
MU_Y = 0.93          # 横の摩擦係数（DY_REF・DY0、静止荷重 FZ0 で）。前の版の自作の値 1.00 から 7% 下げた: ブロックタイヤは舗装では
                     # 溝の分だけ接地が減り、ブロックが横に倒れる（仮定）。ダートでは路面の FRICTION がさらに掛かる
MU_X = 1.02          # 縦（DX_REF・DX0）。前の版 1.05 から 3% だけ下げる。ブロックの縁が前後に食い込むので縦は横ほど落ちない（仮定）。
                     # 縦 / 横 = 1.097（「横より縦が強い」）
LS_EXPY = 0.88       # 荷重の感度の指数（通説: μ = DY_REF × (Fz/FZ0)^(LS_EXP−1)、1 で荷重に比例）。緩い路面のせん断の強さは
LS_EXPX = 0.91       # 押し付ける力にほぼ比例する（モール・クーロンの式で粘着の項が小さい）ので、舗装用より 1 に近くする。縦はブロックが食い込む分さらに近く
FLA = {"f": 7.0, "r": 11.0}    # FRICTION_LIMIT_ANGLE（注記: 力の山の滑り角、度）。低圧・背の高い側面・ブロックのよじれで横の硬さが下がり、
                               # 山が大きな角度に来る（滑り始めの手前が長く穏やか）。2026-11-30 に、ユーザーの指摘「ハンドルをきっても
                               # あまり曲がらない」で 前 11.0 → 7.0°・後 10.2 → 11.0° に直した。峠の試走で、前の滑り角が後ろの 2〜3 倍あり
                               # （横 G 0.35〜0.55 で前 4.1°・後 1.8°）、前の角度を 0.77 倍にすると前の滑り角もほぼ 0.78 倍になった（この値が
                               # ゲームの中の横の硬さをほぼ決めている）。前が先に力を出し、後ろは大きな角度まで粘る（後ろから穏やかに
                               # 滑り出す、ダートで向きを変えやすい性格）
FLEX_DEG_AT_FZ0 = {"f": 0.6, "r": 2.0}   # FLEX（注記: 荷重で増える滑り角）。静止荷重で足す滑り角を度で決め、FLEX = 度 / FZ0（N）。
                                         # 単位を「度 / N」と読んだのは仮定。ブロックのよじれで足す角度。2026-11-30 に前 1.6 → 0.6°・
                                         # 後 1.4 → 2.0° に直した（FRICTION_LIMIT_ANGLE と同じ理由。前の横を硬く、後ろを柔らかく）
RELAX_PER_SIDEWALL = 0.5       # RELAXATION_LENGTH = 断面の高さ × これ（m）。横の遅れの長さは側面のしなやかさで伸びる（タイヤの力学の
                               # 一般論）。比の 0.5 は仮定。前 0.089・後 0.115 m
DAMP_RATIO = 0.12              # タイヤの縦の減衰比 ζ。DAMP = 2 ζ √(RATE × ばね下)。低圧のタイヤはゴムの内部の損失が大きい（仮定）
P_STATIC = 13                  # 冷えた空気圧（psi）。大型 UTV のブロックタイヤの使い方（10〜15 psi 程度）から（仮定）
P_IDEAL = 14                   # 温まって 1 psi 上がった所を最良に
CARCASS_SHARE = 0.65           # 縦ばねのうち、骨格（プライ）が受け持つ割合。残り 0.35 が空気。低圧で荷重を持つ UTV のタイヤは骨格が強い（仮定）。
                               # PRESSURE_SPRING_GAIN = (1 − 割合) × RATE / P_STATIC（1 psi あたり N/m）。注記の「26psi reference」の読みでも
                               # 既定圧で RATE の 65% までしか下がらない（tests/test_tyres.py）
GRIP_LOSS_PER_10PCT = 0.011    # 空気圧が最良から 10% ずれたときのグリップの減り。PRESSURE_D_GAIN（注記: 圧が上がって接地が減る分）を
                               # 1 psi あたりに直す: 0.011 / (0.1 × P_IDEAL)。低圧では 1 psi の割合が大きいので psi あたりは大きくなる
RADIUS_GROWTH_MM = 1.8         # 130 km/h での後輪の半径の伸び（mm）。RADIUS_ANGULAR_K（注記: mm = K × ω）= 1.8 / ω(130 km/h, 後輪)。
                               # バイアスの背の高いタイヤは遠心力で伸びやすい（仮定）

# ---------------------------------------------------------------- 狙いの向きだけで置いた値（式で出せない物）
# (前, 後, 意味の出どころ, 狙い)。狙いが「—」の物は意味を確かめられなかった鍵で、仮置き。
SET = {
    "SPEED_SENSITIVITY": (0.0042, 0.0042, "注記（speed sensitivity）", "速いとブロックがよじれて接地が減る向き（仮定）"),
    "ROLLING_RESISTANCE_0": (14, 14, "注記（定数の項）", "ブロックタイヤは同じ荷重で転がり抵抗が大きい。単位は未確認"),
    "ROLLING_RESISTANCE_1": (0.00115, 0.00115, "注記（速さの 2 乗の項）", "同上"),
    "ROLLING_RESISTANCE_SLIP": (5400, 5400, "注記（滑り角の項）", "同上。滑らせて走るので効きは大きめ"),
    "CAMBER_GAIN": (0.085, 0.085, "注記（キャンバーを滑り角に足す倍率）", "ブロックの肩が角ばり、傾けたときの横力の足しは小さい（仮定）"),
    "DCAMBER_0": (0.7, 0.7, "注記（式 D×(1−(c D0 + c² D1))）", "キャンバーによる摩擦の変化を小さく。3° で −1.7%"),
    "DCAMBER_1": (-7, -7, "注記（同上）", "同上"),
    "FALLOFF_LEVEL": (0.92, 0.92, "CSP（鍵の名だけ）／通説: 山を越えた後に残る割合", "滑ってからの落ち込みが小さい（8%）"),
    "FALLOFF_SPEED": (3.2, 3.2, "未確認（向きが分からない）", "—"),
    "XMU": (0.31, 0.31, "未確認", "—"),
    "FLEX_GAIN": (0.026, 0.026, "未確認", "—"),
    "CX_MULT": (1.06, 1.06, "未確認", "—"),
    "BRAKE_DX_MOD": (0.06, 0.06, "未確認", "—"),
    "PRESSURE_FLEX_GAIN": (0.36, 0.36, "注記（1 psi あたりの FLEX の増え）", "式が分からないので効きは控えめ（仮定）"),
    "PRESSURE_RR_GAIN": (0.48, 0.48, "注記（1 psi あたりの転がり抵抗の増え）", "同上"),
}
THERMAL = {   # 熱（注記の意味）。ダートでは路面とこすれて温まりにくく、温度でグリップがあまり変わらない
    "SURFACE_TRANSFER": (0.011, "注記: 路面から表面への熱の入りやすさ", "砂利は舗装より接地が小さく温まりにくい"),
    "PATCH_TRANSFER": (0.00021, "注記: 表面の場所どうしの熱の伝わり", "ブロックの間の溝で横に伝わりにくい"),
    "CORE_TRANSFER": (0.00041, "注記: 表面と中の空気の間", "厚いブロックが熱を通しにくい"),
    "INTERNAL_CORE_TRANSFER": (0.0046, "未確認（注記なし）", "—"),
    "FRICTION_K": (0.045, "注記: 滑りが熱になる量", "緩い路面では滑りの仕事の一部が砂利を動かすのに使われる"),
    "ROLLING_K": (0.27, "注記: 転がり抵抗の熱", "厚いブロックのたわみで転がりの熱は多め"),
    "GRAIN_GAMMA": (1.3, "注記: ささくれと滑りの関係の指数", "大きく滑ったときだけ効く"),
    "GRAIN_GAIN": (0.22, "注記: ささくれの増え方", "オフロードの硬いゴムはささくれにくい"),
    "BLISTER_GAMMA": (1.3, "注記: ブリスターと滑りの関係の指数", "同上"),
    "BLISTER_GAIN": (0.33, "注記: ブリスターの増え方", "舗装で熱を入れすぎるとブロックが傷む分は残す"),
    "COOL_FACTOR": (3.0, "鍵の名（冷え方）。注記なし", "ブロックが風に当たって冷えやすい"),
    "SURFACE_ROLLING_K": ({"f": 1.06, "r": 1.04}, "未確認（注記なし）", "—"),
}
# 温度（°C）→ グリップの倍率。幅の広い台地にする（ダートで温度を気にしなくてよい）。0 °C で 0.90、50〜90 °C で 1.0、
# 140 °C で 0.955、245 °C で 0.71（熱でブロックが傷む）
TCURVE_LUT = [(0, 0.90), (15, 0.95), (30, 0.98), (50, 1.0), (90, 1.0), (115, 0.985), (140, 0.955), (170, 0.905),
              (205, 0.83), (245, 0.71)]
# 摩耗（AC の仮想の km → グリップ %）。新品のブロックは角が立ってよじれやすく 98.8%、慣らし 4 km で 100%、その後は角が丸まって
# ゆっくり落ちる（230 km で 86%）。後ろは駆動の 60% を受け持つので、同じ落ち方を 0.85 倍の距離で迎える
WEAR_LUT = [(0, 98.8), (1.5, 99.6), (4, 100), (20, 99.4), (45, 98.2), (80, 96.5), (120, 94), (170, 90.5), (230, 86)]
REAR_WEAR_DISTANCE = 0.85
LUT_NAMES = {"wear_f": "dirt_front.lut", "wear_r": "dirt_rear.lut", "tcurve": "tcurve_dirt.lut"}


def sidewall(s, a):
    """断面の高さ（m）= 外径 / 2 − リムの径 / 2（spec.load() の値は倍率込み: 14 インチ × 1.30 = 18.2 インチ）。"""
    return s["tyre_diameter_" + a] / 2 - s["rim_inch"] * INCH / 2


def wear_lut(a):
    k = 1.0 if a == "f" else REAR_WEAR_DISTANCE
    return [(round(x * k, 4), y) for x, y in WEAR_LUT]


def sections(s, ax, inertia):
    """tyres.ini の [FRONT]・[REAR]・[THERMAL_*] を [(節, [(鍵, 値), ...]), ...] で返す。
    ax は physics._axle の軸ごとの値（fz0・tyre_rate・hub・r）、inertia は {f, r} の回転の慣性。"""
    rim = round((s["rim_inch"] + s["scale"]) / 2 * INCH, 4)       # リムのふち（呼びより 1 インチ大きい径。その 1 インチも倍率に従う）まで
    out = []
    for sec, a in (("FRONT", "f"), ("REAR", "r")):
        x = ax[a]; fz0 = x["fz0"]; rate = x["tyre_rate"]
        omega130 = 130 / 3.6 / ax["r"]["r"]
        kv = [("NAME", "Dirt"), ("SHORT_NAME", "DT"), ("TYPE_HINT", "GRAVEL"),
              ("WIDTH", s["tyre_width_" + a]), ("RADIUS", x["r"]), ("RIM_RADIUS", rim),
              ("ANGULAR_INERTIA", inertia[a]), ("DAMP", round(2 * DAMP_RATIO * math.sqrt(rate * x["hub"]))),
              ("RATE", round(rate)),
              ("DY0", MU_Y), ("DY1", round(MU_Y * (LS_EXPY - 1) / (fz0 / 1000), 4)),
              ("DX0", MU_X), ("DX1", round(MU_X * (LS_EXPX - 1) / (fz0 / 1000), 4)),
              ("WEAR_CURVE", LUT_NAMES["wear_" + a]),
              ("SPEED_SENSITIVITY", SET["SPEED_SENSITIVITY"][0]),
              ("RELAXATION_LENGTH", round(sidewall(s, a) * RELAX_PER_SIDEWALL, 5))]
        kv += [(k, SET[k][0 if a == "f" else 1]) for k in ("ROLLING_RESISTANCE_0", "ROLLING_RESISTANCE_1", "ROLLING_RESISTANCE_SLIP")]
        kv += [("FLEX", round(FLEX_DEG_AT_FZ0[a] / fz0, 7)),
               ("CAMBER_GAIN", SET["CAMBER_GAIN"][0]), ("DCAMBER_0", SET["DCAMBER_0"][0]), ("DCAMBER_1", SET["DCAMBER_1"][0]),
               ("FRICTION_LIMIT_ANGLE", FLA[a]), ("XMU", SET["XMU"][0]),
               ("PRESSURE_STATIC", P_STATIC), ("PRESSURE_SPRING_GAIN", round((1 - CARCASS_SHARE) * rate / P_STATIC)),
               ("PRESSURE_FLEX_GAIN", SET["PRESSURE_FLEX_GAIN"][0]), ("PRESSURE_RR_GAIN", SET["PRESSURE_RR_GAIN"][0]),
               ("PRESSURE_D_GAIN", round(GRIP_LOSS_PER_10PCT / (0.1 * P_IDEAL), 5)), ("PRESSURE_IDEAL", P_IDEAL),
               ("FZ0", round(fz0, 1)), ("LS_EXPY", LS_EXPY), ("LS_EXPX", LS_EXPX), ("DX_REF", MU_X), ("DY_REF", MU_Y),
               ("FLEX_GAIN", SET["FLEX_GAIN"][0]), ("FALLOFF_LEVEL", SET["FALLOFF_LEVEL"][0]),
               ("FALLOFF_SPEED", SET["FALLOFF_SPEED"][0]), ("CX_MULT", SET["CX_MULT"][0]),
               ("RADIUS_ANGULAR_K", round(RADIUS_GROWTH_MM / omega130, 4)), ("BRAKE_DX_MOD", SET["BRAKE_DX_MOD"][0])]
        out.append((sec, kv))
    for sec, a in (("THERMAL_FRONT", "f"), ("THERMAL_REAR", "r")):
        kv = []
        for k, (v, _m, _aim) in THERMAL.items():
            kv.append((k, v[a] if isinstance(v, dict) else v))
            if k == "ROLLING_K":
                kv.append(("PERFORMANCE_CURVE", LUT_NAMES["tcurve"]))
        out.append((sec, kv))
    return out


def luts():
    """{ファイル名: [(x, y), ...]}。"""
    return {LUT_NAMES["wear_f"]: wear_lut("f"), LUT_NAMES["wear_r"]: wear_lut("r"), LUT_NAMES["tcurve"]: TCURVE_LUT}
