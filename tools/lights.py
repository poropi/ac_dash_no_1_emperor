"""灯火と計器の照明の設定。data/lights.ini（AC 本体）と extension/ext_config.ini の灯火の節（CSP）を作り、kn5 と突き合わせる。

出典: ~/Documents/develop/ac_kanachu_bus/tools/lights.py（ゲームで点灯・ブレーキ灯を確認済み）。ウインカー・行先表示は
この車に無いので外し、後退灯（外装 report.md の「赤い尾灯2灯の中を尾灯・制動灯・後退灯に分けた」）を足した。
ノード名は主 kn5 に実在するメッシュ名（設計書 §3 の LIGHT_*。外装 design/exterior/report.md の表）。依頼 04e から、後ろの発光体の
手前に区画ごとのレンズ（LENSES）がある。8 灯とも別のメッシュで、
マテリアルは 1 つの light_emit を共有する。AC の lights.ini と CSP の EMISSIVE_* はメッシュの名前で発光を当てるので、
共有のままでブレーキ灯だけを光らせられる（バスも同じ作り）。座標は kn5 座標（x 左、y 上、z 前）。
"""
import re

import numpy as np

import kn5io

EMIT_MATERIAL = "light_emit"
HEAD = ["LIGHT_HEAD_L", "LIGHT_HEAD_R"]
TAIL = ["LIGHT_TAIL_L", "LIGHT_TAIL_R"]
BRAKE = ["LIGHT_BRAKE_L", "LIGHT_BRAKE_R"]
REVERSE = ["LIGHT_REVERSE_L", "LIGHT_REVERSE_R"]
ALL_NODES = HEAD + TAIL + BRAKE + REVERSE
# 計器の照明（M4、2026-11-29 ユーザー「夜だとメーター類が灯火していないので全く見えない」）。運転席の 4 つの計器は、文字盤
# （<名> printed scale、材質 interior_gauge_face。テクスチャ interior_dial_print.dds は暗い地にクリーム色の目盛り・数字）と
# 針（<名> vermilion needle、材質 interior_gauge_pointer、朱色）が計器ごとに別のメッシュ。発光はテクスチャの色に掛かるので、
# 文字盤は目盛り・数字が明るく、地は暗いまま。ヘッドライトと一緒に点き、消すと消える（AC の [LIGHT_n] と CSP の EMISSIVE_LIGHT）。
GAUGES = ["Rpm", "Oil", "Temp", "Fuel"]
DIALS = ["%s printed scale" % g for g in GAUGES]
NEEDLES = ["%s vermilion needle" % g for g in GAUGES]
GAUGE_NODES = DIALS + NEEDLES
# 後ろのレンズ（依頼 04e、design/exterior/report.md「依頼 04e」）。発光体 LIGHT_TAIL/BRAKE/REVERSE_* の手前に、区画ごとに 1 つ。
# 尾灯・制動灯は赤い透過 glass_light_red（不透明度 0.94。後ろの発光体の光は 6% しか通らない）、後退灯は透明の glass_light。
# レンズにも発光体と同じ系統の発光を当てる。発光はテクスチャの色に掛かるので、赤いレンズは赤く、後退灯のレンズは白く光る。
TAIL_LENS = ["Tail light flutes TAIL_L", "Tail light flutes TAIL_R"]
BRAKE_LENS = ["Tail light flutes BRAKE_L", "Tail light flutes BRAKE_R"]
REVERSE_LENS = ["Tail light flutes REVERSE_L", "Tail light flutes REVERSE_R"]
LENSES = TAIL_LENS + BRAKE_LENS + REVERSE_LENS
MATERIAL = {**{n: EMIT_MATERIAL for n in ALL_NODES}, **{n: "interior_gauge_face" for n in DIALS},
            **{n: "interior_gauge_pointer" for n in NEEDLES}, **{n: "glass_light_red" for n in TAIL_LENS + BRAKE_LENS},
            **{n: "glass_light" for n in REVERSE_LENS}}
# ヘッドライトのレンズ（glass_light）。光源をこの前面より前に置く
HEAD_GLASS = {"LIGHT_HEAD_L": "Headlamp optical glass L", "LIGHT_HEAD_R": "Headlamp optical glass R"}
HEAD_LIGHT_AHEAD = 0.02     # 光源をレンズの前面からこれだけ前に置く [m]

# 色（AC の lights.ini は発光の RGB、CSP は R,G,B, 倍率）。値はバスに合わせ、ブレーキ灯だけ赤にした
# （バスの BRAKE COLOR 150,75,50 は参考にした車の値で橙寄り。この車は尾灯・制動灯・後退灯が別の箱なので、制動灯を赤くして見分ける）
AC_HEAD = "10,10,13"
AC_TAIL = "6,0.4,0.3"
AC_BRAKE = "120,6,3"
AC_BRAKE_OFF = "0,0,0"      # 制動灯は尾灯と別の箱。ライト点灯中も踏まなければ消す
# 計器の照明は暖かい白（電球の色）。クリーム色の数字（テクスチャ 約 0.9）が明るく読め、暗い地（約 0.12）はほぼ黒のまま
AC_DIAL = "1.2,0.95,0.65"
AC_NEEDLE = "1.5,1.2,0.9"   # 朱色の針（テクスチャの G・B が小さい）を文字盤と同じくらいの明るさに
CSP_BRAKE = "115,2,1, 1.5"  # 制動灯の発光（EMISSIVE_BRAKE_0）。路面への光を弱めても、灯そのものの明るさはこのまま

# 制動灯が路面を照らす光源（CSP の [LIGHT_BRAKE_0]）。2026-11-29 夜の試走 drive_yabitsu_20261129_232737 で、ブレーキを踏むと
# 後ろの路面が広く濃い赤になった（ライト点灯中は踏まなくても薄く赤い）。この光源の節は書いていなかったので、CSP が
# EMISSIVE_BRAKE と lights.ini の [BRAKE_n] の発光から推測して作っていた。CSP の文書（acc-extension-config の wiki
# 「Cars – Lights」）: 「CSP creates dynamic light sources for cars based on emissive meshes defined in lights.ini and custom
# emissives. Most parameters are automatically guessed ... but you can override everything manually」、制動灯の既定は
# RANGE 5 m（RAW_RANGE=0 では内部で調整される）・SPOT は約 175°、色は発光の色から推測。「Cars – Emissive objects」:
# CAST_LIGHT の既定は 1。→ 範囲・広がり・色を書いて上書きする（POSITION と MIRROR は書かず推測のまま。依頼 04e で灯火の
# メッシュが変わっても追従する）。目安は実際の車らしく、後ろ 2〜3 m の路面がうっすら赤い程度。値は夜の試走で詰める前提の初期値。
BRAKE_LIGHT_RANGE = 3.0     # [m] RAW_RANGE=1 で内部の調整なし。灯の高さ 0.93 m なので路面に届くのは灯の後ろ √(3²−0.93²) ≈ 2.85 m まで
BRAKE_LIGHT_SPOT = 120      # [°] 推測の既定（約 175、ほぼ半球）より狭く。下向き 0.1 と合わせて、横や上へ広がる赤を減らす
BRAKE_LIGHT_COLOR = "1, 0.04, 0.02, 1"   # RGBM。推測は発光 115,2,1 ×1.5 から作られて強すぎた


def lights_ini():
    """data/lights.ini。ヘッドライト・尾灯（発光体とレンズ）・計器の照明はライト点灯で光り、制動灯（発光体とレンズ）は踏むと光る。
    後退灯は CSP（ext_config.ini）側。レンズには発光体と同じ色を当てる（赤いテクスチャに掛かって赤く光る）。"""
    secs = ["[HEADER]\nVERSION=3\n"]
    col = {**{n: AC_HEAD for n in HEAD}, **{n: AC_TAIL for n in TAIL + TAIL_LENS}, **{n: AC_DIAL for n in DIALS},
           **{n: AC_NEEDLE for n in NEEDLES}}
    for i, n in enumerate(HEAD + TAIL + TAIL_LENS + GAUGE_NODES):
        secs.append("[LIGHT_%d]\nNAME=%s\nCOLOR=%s\n" % (i, n, col[n]))
    for i, n in enumerate(BRAKE + BRAKE_LENS):
        secs.append("[BRAKE_%d]\nNAME=%s\nCOLOR=%s\nOFF_COLOR=%s\n" % (i, n, AC_BRAKE, AC_BRAKE_OFF))
    return "\n".join(secs)


def _world_vertices(kn5):
    """{メッシュ名: (N, 3) の kn5 座標の頂点}（同名は最初の 1 つ）。"""
    out = {}

    def walk(n, M):
        if n.cls == 1 and n.matrix is not None:
            M = M @ np.array(n.matrix).reshape(4, 4).T
        if n.cls == 2 and n.name not in out:
            v = np.frombuffer(n.vertices, np.float32).reshape(-1, 11)[:, :3].astype(np.float64)
            out[n.name] = (M[:3, :3] @ v.T).T + M[:3, 3]
        for c in n.children:
            walk(c, M)
    walk(kn5.root, np.eye(4))
    return out


def node_centers(kn5_path, names=ALL_NODES):
    """主 kn5 の各メッシュの頂点の中心（kn5 座標）。"""
    vs = _world_vertices(kn5io.read(str(kn5_path)))
    return {n: tuple(float(x) for x in vs[n].mean(0)) for n in names if n in vs}


def head_light_positions(kn5_path):
    """{LIGHT_HEAD_*: (x, y, z)}。x・y は発光体の中心、z はレンズ（HEAD_GLASS）の前面 + HEAD_LIGHT_AHEAD。"""
    vs = _world_vertices(kn5io.read(str(kn5_path)))
    out = {}
    for n in HEAD:
        c = vs[n].mean(0)
        out[n] = (float(c[0]), float(c[1]), float(vs[HEAD_GLASS[n]][:, 2].max() + HEAD_LIGHT_AHEAD))
    return out


def _v(*xs):
    return ", ".join("%.4f" % x for x in xs)


def ext_config(pos, head_pos):
    """CSP の灯火の節。pos は ALL_NODES の名前 -> 中心、head_pos は head_light_positions の値。"""
    t = ["""; ---- 灯火（tools/lights.py。書き方は神奈中バス MOD に合わせた）。発光は NAME のメッシュ名に色を当てる（OFF_COLOR が消灯時）
[BASIC]
; ハイビームは持たない。ロービームだけ。ウインカーも無い
IS_LOW_BEAM_AVAILABLE=1
HEADLIGHTS_ARE_HEADLIGHTS=1

[LIGHTING]
EMISSIVE_MULT=3
"""]
    a = t.append
    # ヘッドライトの光源。発光体（LIGHT_HEAD_*）の中心の高さ（地上 0.96 m）から、レンズの少し前に置く。
    # 下向き 0.05 で約 19 m 先の路面に光の中心が当たる
    for i, n in enumerate(HEAD):
        a("""; ヘッドライトの光源（%s の中心、レンズの前面より %.2f m 前）
[LIGHT_HEADLIGHT_%d]
POSITION=%s
DIRECTION=0, -0.05, 1
COLOR=1, 0.85, 0.7, 3.5
RANGE=40
SPOT=80
SPOT_SHARPNESS=0.4
SPOT_EDGE=0.12, 0.12, 0.12
SPOT_EDGE_SHARPNESS=10
DIFFUSE_CONCENTRATION=0.88
LOWBEAM_RANGE_MAX=120
LOWBEAM_RANGE_MULT=1.0
LOWBEAM_RANGE_ONCOMING_MULT=1.2
FADE_AT=400
FADE_SMOOTH=50
AFFECTS_TRACK=1
NO_SELF_SPECULAR=1
""" % (n, HEAD_LIGHT_AHEAD, i, _v(*head_pos[n])))
    a("""; ヘッドライトの発光体の発光（ライト点灯で光る）
[EMISSIVE_LIGHT_0]
NAME=%s
COLOR=27,24,20, 3.5
OFF_COLOR=0,0,0
LAG=0.65
SIMULATE_HEATING=0.6
LOCATION=FRONT

; 尾灯の発光（ライト点灯で光る）。CAST_LIGHT=0: 路面を照らす光源を作らせない（既定 1。試走 232737 で、踏まないときも後ろの
; 路面が制動灯の 4 割ほど赤かった。実際の尾灯は路面をほとんど照らさない）
[EMISSIVE_LIGHT_1]
NAME=%s
COLOR=40,1,0.5, 0.9
OFF_COLOR=0,0,0
LAG=0.7
SIMULATE_HEATING=0.6
LOCATION=REAR
CAST_LIGHT=0

; 制動灯（踏むと光る。尾灯と別の箱なので、ライト点灯中も踏まなければ消える）
[EMISSIVE_BRAKE_0]
NAME=%s
COLOR=%s
OFF_COLOR=0,0,0
LAG=0.8
SIMULATE_HEATING=0.6
LOCATION=REAR

; 制動灯が路面を照らす光源。書かないと CSP が発光から推測し、後ろの路面が広く濃い赤になる（tools/lights.py の BRAKE_LIGHT_*）。
; POSITION・MIRROR は書かない（制動灯のメッシュから推測のまま）。消えている間（OFF_COLOR 未設定）は COLOR × OFF_MULT 0.1
[LIGHT_BRAKE_0]
DIRECTION=0, -0.1, -1
SPOT=%d
SPOT_SHARPNESS=0.3
COLOR=%s
RANGE=%.2f
RAW_RANGE=1
RANGE_GRADIENT_OFFSET=0
AFFECTS_TRACK=1
VOLUMETRIC_LIGHT=0

; 後退灯（リバースギアで光る）
[EMISSIVE_REVERSE_0]
NAME=%s
COLOR=65,55,35, 1.2
OFF_COLOR=0,0,0
LAG=0.7
SIMULATE_HEATING=0.3
LOCATION=REAR
CAST_LIGHT=1
""" % (", ".join(HEAD), ", ".join(TAIL), ", ".join(BRAKE), CSP_BRAKE, BRAKE_LIGHT_SPOT, BRAKE_LIGHT_COLOR,
       BRAKE_LIGHT_RANGE, ", ".join(REVERSE)))
    # 後ろのレンズ（依頼 04e）。メッシュ名に空白があるので 1 節に 1 つ。光源は作らせない（CAST_LIGHT=0。路面への光は発光体の節と
    # [LIGHT_BRAKE_0] だけ）。色・LAG・LOCATION は同じ区画の発光体と同じ
    lens = [("LIGHT", n, "尾灯のレンズ（ライト点灯で光る）", "40,1,0.5, 0.9", "0.7", "0.6") for n in TAIL_LENS] + \
           [("BRAKE", n, "制動灯のレンズ（踏むと光る）", CSP_BRAKE, "0.8", "0.6") for n in BRAKE_LENS] + \
           [("REVERSE", n, "後退灯のレンズ（リバースで白く光る）", "65,55,35, 1.2", "0.7", "0.3") for n in REVERSE_LENS]
    nxt = {"LIGHT": 2, "BRAKE": 1, "REVERSE": 1}
    for kind, n, what, color, lag, heat in lens:
        a("""; %s
[EMISSIVE_%s_%d]
NAME=%s
COLOR=%s
OFF_COLOR=0,0,0
LAG=%s
SIMULATE_HEATING=%s
LOCATION=REAR
CAST_LIGHT=0
""" % (what, kind, nxt[kind], n, color, lag, heat))
        nxt[kind] += 1
    # 計器の照明。メッシュ名に空白があるので 1 節に 1 つ（カンマの並びにしない）
    for i, n in enumerate(GAUGE_NODES):
        a("""; 計器の照明（%s。ライト点灯で光る）
[EMISSIVE_LIGHT_%d]
NAME=%s
COLOR=%s, 1
OFF_COLOR=0,0,0
LAG=0.3
SIMULATE_HEATING=0
LOCATION=NONE
""" % ("文字盤" if n in DIALS else "針", i + 2 + len(TAIL_LENS), n, AC_DIAL if n in DIALS else AC_NEEDLE))
    return "\n".join(t)


def ext_config_for(kn5_path):
    """主 kn5 から位置を測って ext_config の灯火の節を返す。灯火のノードが無ければ止める。"""
    pos = node_centers(kn5_path)
    miss = [n for n in ALL_NODES if n not in pos]
    if miss:
        raise RuntimeError("主 kn5 に灯火のノードが無い: %s" % ", ".join(miss))
    return ext_config(pos, head_light_positions(kn5_path))


# ---- 突き合わせ（validate とテストが使う）

def _sections(text):
    out, cur = {}, None
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith(";"):
            continue
        m = re.match(r"\[(.+)\]$", line)
        if m:
            cur = out.setdefault(m.group(1), {})
        elif cur is not None:
            k, _, v = line.partition("=")
            cur[k.strip()] = v.strip()
    return out


def referenced_names(lights_text, ext_text):
    """[(ファイル, 節, メッシュ名)]。lights.ini の LIGHT_*・BRAKE_* と ext_config の EMISSIVE_* の NAME（カンマ区切り）。"""
    out = []
    for fname, text, pre in (("lights.ini", lights_text, ("LIGHT_", "BRAKE_")), ("ext_config.ini", ext_text, ("EMISSIVE_",))):
        for sec, kv in _sections(text).items():
            if sec.startswith(pre) and "NAME" in kv:
                out += [(fname, sec, n.strip()) for n in kv["NAME"].split(",") if n.strip()]
    return out


def problems(lights_text, ext_text, kn5):
    """灯火の設定が kn5 を正しく指しているか。問題の文のリスト。
    - lights.ini・ext_config の NAME がすべて kn5 のメッシュにあり、材質が MATERIAL のとおり（灯火は light_emit、計器は文字盤・針の材質）。
    - ALL_NODES と GAUGE_NODES がどれかの節に入っている（作った灯火・計器の照明が抜けていない）。
    - ext_config の LIGHT_HEADLIGHT_* の光源が、ヘッドライトのレンズの前面より前で、発光体の前後左右の幅の中にある。"""
    meshes = {n.name: n for n in kn5io.walk(kn5.root) if n.cls == 2}
    bad = []
    refs = referenced_names(lights_text, ext_text)
    for fname, sec, n in refs:
        if n not in meshes:
            bad.append("%s の [%s] の %s が kn5 のメッシュに無い" % (fname, sec, n))
        elif kn5.materials[meshes[n].matid].name != MATERIAL.get(n, EMIT_MATERIAL):
            bad.append("%s の [%s] の %s の材質が %s（%s でない）" % (fname, sec, n, kn5.materials[meshes[n].matid].name,
                                                              MATERIAL.get(n, EMIT_MATERIAL)))
    used = {n for _, _, n in refs}
    bad += ["灯火 %s がどの節にも無い" % n for n in ALL_NODES + LENSES + GAUGE_NODES if n not in used]
    vs = _world_vertices(kn5)
    secs = _sections(ext_text)
    for i, n in enumerate(HEAD):
        sec = secs.get("LIGHT_HEADLIGHT_%d" % i)
        if sec is None:
            bad.append("ext_config.ini に [LIGHT_HEADLIGHT_%d] が無い" % i)
            continue
        if n not in vs or HEAD_GLASS[n] not in vs:
            continue
        p = np.array([float(x) for x in sec["POSITION"].split(",")])
        lo, hi = vs[n].min(0), vs[n].max(0)
        if not (lo[0] <= p[0] <= hi[0] and lo[1] <= p[1] <= hi[1]):
            bad.append("[LIGHT_HEADLIGHT_%d] の POSITION %s が %s の幅・高さの外" % (i, p.round(4).tolist(), n))
        if p[2] <= vs[HEAD_GLASS[n]][:, 2].max():
            bad.append("[LIGHT_HEADLIGHT_%d] の POSITION %s がレンズ %s の前面より後ろ" % (i, p.round(4).tolist(), HEAD_GLASS[n]))
    return bad
