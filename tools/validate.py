#!/usr/bin/env python3
"""成果物フォルダの検査。validate(car_dir) -> 問題のリスト（空なら合格）。

使い方: python3 tools/validate.py [<car_dir>] [--box]
既定は外装（M2）のビルドで、足まわりの規約（DIR_ 方式・設計書 §5）・マテリアル名・キャノピーの両面・LOD も検査する。
--box は M1 の箱のビルド（右輪のダンパーが SUSP_ の子・試験棒 PROBE_ があるので、足まわりの規約の検査を外す）。
外装（M3 の運転席つき）では、運転席の空と回転軸（cockpit_problems）、針の名前（instrument_problems）、目（eye_problems）、
運転手（自作、tools/driver.py）は外装・箱のどちらでも、置き場の骨（cockpit_points.DRIVER_HIP_BONE）が DRIVER_HIP にあること・骨と左右・driver3d.ini（driver_problems）を見る。
運転手の体の kn5 は <car_dir>/../driver/dash_emperor_driver.kn5。
出典: ~/Documents/develop/ac_kanachu_bus/tools/validate.py（鏡・スキン 2 種の検査を外し、運転手・針・目の検査はこの車の作りで書き直した）
"""
import functools
import hashlib
import json
import sys
import tempfile
import zipfile
from pathlib import Path

import numpy as np

import cockpit_points
import csp
import hardpoints
import kn5io
import ksanim
import lights
import paths
import physics
import readme
import spec

MAIN = paths.CAR_NAME + ".kn5"
NODES = ("WHEEL_LF", "WHEEL_RF", "WHEEL_LR", "WHEEL_RR", "SUSP_LF", "SUSP_RF", "SUSP_LR", "SUSP_RR")
# 必須ファイルは「動く 3 台すべてにあるもの」から決めた（バス MOD で調べた: ks_toyota_ae86、tky_bus_jetset、nix_suzuki_swift_sport_ht81s）。
# data.acd は data/ と同等とみなして data/*.ini の名前で比べた。車名入りのファイル（主 kn5・sfx/<車名>.bank）は車名だけ置き換えて必須。
COMMON_FILES = ["collider.kn5", "driver_base_pos.knh", "animations/steer.ksanim", "body_shadow.png",
                "tyre_0_shadow.png", "tyre_1_shadow.png", "tyre_2_shadow.png", "tyre_3_shadow.png",
                "logo.png", "ui/ui_car.json", "ui/badge.png"]
COMMON_DATA = ("aero.ini ai.ini ambient_shadows.ini brakes.ini cameras.ini car.ini colliders.ini damage.ini "
               "dash_cam.ini digital_instruments.ini driver3d.ini drivetrain.ini electronics.ini engine.ini "
               "escmode.ini lights.ini lods.ini mirrors.ini power.lut proview_nodes.ini setup.ini sounds.ini "
               "suspension_graphics.ini suspensions.ini throttle.lut tyres.ini wing_animations.ini "
               "wing_body_AOA_CD.lut wing_body_AOA_CL.lut wing_front_AOA_CD.lut wing_front_AOA_CL.lut "
               "wing_rear_AOA_CD.lut wing_rear_AOA_CL.lut").split()
# 3 台に共通だが M1 では作らないもの。バス MOD では実機でこれ無しで動いた。
# 運転手の 3 ファイル（data/driver3d.ini・driver_base_pos.knh・animations/steer.ksanim）はここに入れない: 無いと物理開始直後に
# CSP が落ちる（Vault の記録: アクセス違反 null+0xb8）。この車は自作の運転手（tools/driver.py）のものを必須にする（assemble.py）。
M1_ABSENT = {"data/digital_instruments.ini", "data/escmode.ini", "data/proview_nodes.ini",
             "data/suspension_graphics.ini", "data/throttle.lut", "data/wing_animations.ini",
             "data/wing_front_AOA_CD.lut", "data/wing_front_AOA_CL.lut", "data/wing_rear_AOA_CD.lut",
             "data/wing_rear_AOA_CL.lut"}
DRIVER_FILES = ("data/driver3d.ini", "driver_base_pos.knh", "animations/steer.ksanim")
OWN_FILES = ["sfx/GUIDs.txt", "extension/ext_config.ini"] + ["animations/spring_%s.ksanim" % w for w in csp.WHEELS]
COMMON_ALL = COMMON_FILES + ["data/" + n for n in COMMON_DATA]
# 配る物の説明書き（tools/readme.py。車のフォルダの直下と zip の直下）
FIXED = [MAIN, "sfx/%s.bank" % paths.CAR_NAME, readme.NAME] + OWN_FILES + [f for f in COMMON_ALL if f not in M1_ABSENT]
BORROWED = paths.WORK / "refs" / "borrowed"     # 調べるために置いた Kunos の車などのファイル（git に入れない。配ってはいけない）
SKIN_FILES = ("ui_skin.json", "livery.png", "preview.jpg")
MAX_VERTS = 65535
HARDPOINTS = paths.WORK / "design" / "hardpoints.json"
MATERIALS = paths.WORK / "tools" / "materials.json"
JOINT_TOL = 0.001          # 関節の位置とハードポイント表のずれの上限 [m]
DOT_MIN = 0.99             # 静止で、部品の kn5 ローカル +X と DIR_ への向きの内積の下限
SPRING_LEN_TOL = 0.005     # ばねのメッシュの両端と、ばね受け（原点 0・静止の受けの間の長さ）とのずれの上限 [m]
TWO_SIDED = ("canopy_blue",)   # 裏から見ても消えてはいけないマテリアル（設計書 §3「キャノピー」）


def data_files():
    with tempfile.TemporaryDirectory() as t:
        return physics.build(t)


def mesh_children_problems(root):
    """Kunos の kn5 はメッシュが葉だけ。メッシュに子があると CSP が Node::Node で落ちた。"""
    return ["メッシュ %s に子ノードがある（dummy の下に <名前>_GEO として置く）" % n.name
            for n in kn5io.walk(root) if n.cls == 2 and n.children]


def collider_problems(root):
    """AC は root -> mesh の 2 階層だと initPhysics で落ちる。mesh の親は root ではない dummy でなければならない。"""
    bad = []

    def walk(n, parent):
        if n.cls == 2 and (parent is None or parent.cls != 1 or parent is root):
            bad.append("collider.kn5 の mesh %s の親が root か dummy でない（root -> dummy -> mesh が要る）" % n.name)
        for c in n.children:
            walk(c, n)
    walk(root, None)
    return bad


def _mat(n):
    """kn5 のダミーの行列（行優先 4x4 の転置で保存）。メッシュは単位行列。"""
    return np.array(n.matrix, "f8").reshape(4, 4).T if n.cls == 1 and n.matrix is not None else np.eye(4)


def _index(root):
    """name -> (node, parent, 世界行列)。根の行列も掛ける。"""
    out = {}

    def rec(n, parent, M):
        M = M @ _mat(n)
        out.setdefault(n.name, (n, parent, M))
        for c in n.children:
            rec(c, n, M)
    rec(root, None, np.eye(4))
    return out


def _kn5_pt(p):
    """Blender(bx, by, bz) -> kn5(-bx, bz, by)"""
    return np.array([-p[0], p[2], p[1]], "f8")


def _unit(v):
    n = np.linalg.norm(v)
    return v / n if n > 0 else v


def link_name(w):
    return "TIEROD" if w[1] == "F" else "TOELINK"


def rig_parts(w):
    """DIR_ で向きを変える部品（X と DIR_X の対）。設計書 §5 の表。"""
    return ("ARM_UP", "ARM_LO", "DAMPER_TOP", "DAMPER_ROD", "SHAFT", link_name(w))


def rig_table(hp, w):
    """{ノード名: (親の名前（None は根）, Blender の世界の点)}。設計書 §5 の表と design/hardpoints.json から。"""
    h = hp["wheels"][w]["points"]
    c = hp["wheels"][w]["wheel_centre"]
    mid = lambda a, b: [(h[a][i] + h[b][i]) / 2 for i in range(3)]
    s, lk = "SUSP_" + w, link_name(w)
    seat = spring_seat(hp, w)
    return {
        "WHEEL_" + w: (None, c), "SUSP_" + w: (None, c),
        "ARM_UP_" + w: (None, mid("ARM_UP_IN_F", "ARM_UP_IN_R")), "DIR_ARM_UP_" + w: (s, h["ARM_UP_OUT"]),
        "ARM_LO_" + w: (None, mid("ARM_LO_IN_F", "ARM_LO_IN_R")), "DIR_ARM_LO_" + w: (s, h["ARM_LO_OUT"]),
        "DAMPER_TOP_" + w: (None, h["DAMPER_TOP"]), "DIR_DAMPER_TOP_" + w: ("ARM_LO_" + w, h["DAMPER_BOT"]),
        "DAMPER_ROD_" + w: ("ARM_LO_" + w, h["DAMPER_BOT"]), "DIR_DAMPER_ROD_" + w: (None, h["DAMPER_TOP"]),
        "SPRING_" + w: ("DAMPER_TOP_" + w, seat),
        "SHAFT_" + w: (None, h["SHAFT_IN"]), "DIR_SHAFT_" + w: (s, h["SHAFT_OUT"]),
        "%s_%s" % (lk, w): (s, h["TIEROD_OUT"]), "DIR_%s_%s" % (lk, w): (None, h["TIEROD_IN"]),
    }


def spring_seat(hp, w):
    """上のばね受け（SPRING_<w> の原点、Blender の世界）: 上の取付アイから下のアイへ、軸に沿って SPRING_SEAT_TOP（外装 01b）。"""
    h = hp["wheels"][w]["points"]
    top, bot = np.array(h["DAMPER_TOP"], "f8"), np.array(h["DAMPER_BOT"], "f8")
    return (top + hardpoints.SPRING_SEAT_TOP * _unit(bot - top)).tolist()


def rig_dots(root):
    """{部品名: 静止の kn5 ローカル +X と DIR_ への向きの内積}（両方あるものだけ）。"""
    idx = _index(root)
    out = {}
    for w in csp.WHEELS:
        for part in rig_parts(w):
            x, d = "%s_%s" % (part, w), "DIR_%s_%s" % (part, w)
            if x in idx and d in idx:
                W = idx[x][2]
                out[x] = float(_unit(W[:3, 0]) @ _unit(idx[d][2][:3, 3] - W[:3, 3]))
    return out


def rig_problems(root, hp):
    """足まわりの規約（設計書 §5・M1 の試走で確定したこと）。問題のリストを返す。
    - 根の行列は単位行列。WHEEL_*・SUSP_* は根の直下。各ノードの親は §5 の表どおり（ダンパーは 4 輪とも ARM_LO_<w> の連鎖）。
    - 関節の位置（ダミーの原点・DIR_ の位置）がハードポイント表と 1 mm 以内。ダミーに拡大縮小が無い。
    - 全ての X に DIR_X があり、全ての DIR_X に X がある。静止で X の kn5 ローカル +X が DIR_X を向く（内積 > 0.99）。
    - アーム・駆動軸・タイロッド／トーリンクの kn5 ローカル Y はおおむね上（AC の向け直しで回りが小さい）。
    - SPRING_<w>（外装 01b の決まり）: 原点は上のばね受け（上の取付アイから軸に沿って 0.072 m、上の表の 1 mm に含む）。
      kn5 ローカル Y が上の取付→下の取付。子のばねのメッシュはローカル Y の 0〜静止の受けの間の長さ（取付アイ間 − 0.104 m）
      に両端とも SPRING_LEN_TOL 以内で収まる（csp.py が Y をこの長さの比で伸び縮みさせる前提）。"""
    bad = []
    if not np.allclose(_mat(root), np.eye(4), atol=1e-6):
        bad.append("根 %s の行列が単位行列でない" % root.name)
    idx = _index(root)
    for w in csp.WHEELS:
        for name, (par, p) in rig_table(hp, w).items():
            if name not in idx:
                bad.append("%s が無い" % name)
                continue
            node, parent, W = idx[name]
            pn = None if parent is root else (parent.name if parent else "(なし)")
            if pn != par:
                bad.append("%s の親が %s（設計書 §5 では %s）" % (name, pn or "根", par or "根"))
            if node.cls != 1:
                bad.append("%s がダミーでない" % name)
            d = float(np.linalg.norm(W[:3, 3] - _kn5_pt(p)))
            if d > JOINT_TOL:
                bad.append("%s の位置がハードポイント表から %.2f mm ずれている" % (name, d * 1000))
            sc = np.linalg.norm(W[:3, :3], axis=0)
            if not np.allclose(sc, 1.0, atol=1e-3):
                bad.append("%s に拡大縮小がある（軸の長さ %s）" % (name, np.round(sc, 4).tolist()))
        for part in rig_parts(w):
            x, dn = "%s_%s" % (part, w), "DIR_%s_%s" % (part, w)
            if x in idx and dn in idx:
                W = idx[x][2]
                dot = float(_unit(W[:3, 0]) @ _unit(idx[dn][2][:3, 3] - W[:3, 3]))
                if dot <= DOT_MIN:
                    bad.append("%s の kn5 ローカル +X が %s を向いていない（内積 %.4f）" % (x, dn, dot))
        for part in ("ARM_UP", "ARM_LO", "SHAFT", link_name(w)):
            x = "%s_%s" % (part, w)
            if x in idx and _unit(idx[x][2][:3, 1])[1] <= 0.5:
                bad.append("%s の kn5 ローカル Y が上を向いていない（世界の上との内積 %.3f）" % (x, _unit(idx[x][2][:3, 1])[1]))
        sp = "SPRING_" + w
        if sp in idx:
            h = hp["wheels"][w]["points"]
            top, bot = _kn5_pt(h["DAMPER_TOP"]), _kn5_pt(h["DAMPER_BOT"])
            length = float(np.linalg.norm(bot - top)) - hardpoints.SPRING_SEAT_TOP - hardpoints.SPRING_SEAT_BOT   # 受けの間
            dot = float(_unit(idx[sp][2][:3, 1]) @ _unit(bot - top))
            if dot <= DOT_MIN:
                bad.append("%s の kn5 ローカル Y が上の取付→下の取付を向いていない（内積 %.4f）" % (sp, dot))
            meshes = [c for c in idx[sp][0].children if c.cls == 2 and len(c.vertices)]
            if not meshes:
                bad.append("%s の下にばねのメッシュが無い" % sp)
            else:
                y = np.concatenate([np.frombuffer(m.vertices, "<f4").reshape(-1, 11)[:, 1] for m in meshes])
                if abs(float(y.min())) > SPRING_LEN_TOL or abs(float(y.max()) - length) > SPRING_LEN_TOL:
                    bad.append("%s のばねがローカル Y の 0〜%.4f m（ばね受けの間）に収まっていない（%.4f〜%.4f）"
                               % (sp, length, float(y.min()), float(y.max())))
    for name in idx:
        if name.startswith("DIR_") and name[4:] not in idx:
            bad.append("%s に対応する %s が無い" % (name, name[4:]))
    return bad


def material_problems(k, defs):
    """kn5 のマテリアル名が materials.json にある（運転席の interior_* は prepare_blend が別に作るので除く）。"""
    return ["マテリアル %s が materials.json に無い" % m.name for m in k.materials
            if m.name not in defs and not m.name.startswith("interior_")]


def two_sided_problems(k, materials=TWO_SIDED):
    """裏から見ても消えてはいけないメッシュ（キャノピー）: 全ての辺が逆向きでも使われている（閉じた形か、面を両向きに張った形）。"""
    bad = []
    for n in kn5io.walk(k.root):
        if n.cls != 2 or not len(n.vertices) or n.matid >= len(k.materials) or k.materials[n.matid].name not in materials:
            continue
        key = np.round(np.frombuffer(n.vertices, "<f4").reshape(-1, 11)[:, :3] / 1e-4).astype("i8")
        _, vid = np.unique(key, axis=0, return_inverse=True)
        t = vid.ravel()[np.array(n.indices, "i8").reshape(-1, 3)]
        e = {(int(a), int(b)) for tri in t for a, b in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0]))}
        lone = sum(1 for a, b in e if (b, a) not in e)
        if lone:
            bad.append("%s（%s）が片面だけ: 逆向きの面が無い辺 %d / %d" % (n.name, k.materials[n.matid].name, lone, len(e)))
    return bad


def same_dummy_tree(a, b):
    """b のダミーの名前と親が a と同じ（LOD B の決まり。設計書 §5「LOD」）。違いのリストを返す。"""
    def tree(root):
        out = {}
        for n in kn5io.walk(root):
            for c in n.children:
                if c.cls == 1:
                    out[c.name] = None if n is root else n.name
        return out
    ta, tb = tree(a), tree(b)
    bad = ["LOD のダミー %s が無い" % n for n in sorted(set(ta) - set(tb))]
    bad += ["LOD に A に無いダミー %s がある" % n for n in sorted(set(tb) - set(ta))]
    bad += ["LOD のダミー %s の親が %s（A では %s）" % (n, tb[n] or "根", ta[n] or "根")
            for n in sorted(set(ta) & set(tb)) if ta[n] != tb[n]]
    return bad


def lod_problems(car, main_root, box=False):
    """data/lods.ini の LOD を検査する。LOD_0 は主 kn5。ほかはファイルがあり、メッシュに子が無く、頂点が上限以下、
    WHEEL_*・SUSP_* が根の直下にある。外装では LOD_1（B）のダミーの名前と階層が A と同じで、足まわりの規約も満たす。"""
    ini = car / "data" / "lods.ini"
    if not ini.is_file():
        return []
    lods = sorted((sec, v) for sec, v in physics.read_ini(ini).items() if sec.startswith("LOD_"))
    bad = []
    for sec, v in lods:
        f = v.get("FILE", "")
        if sec == "LOD_0":
            if f != MAIN:
                bad.append("lods.ini の LOD_0 が %s（%s であるべき）" % (f, MAIN))
            continue
        if not (car / f).is_file():
            bad.append("無い: %s（lods.ini の %s）" % (f, sec))
            continue
        try:
            k = kn5io.read(car / f)
        except Exception as e:
            bad.append("%s を読めない: %s" % (f, e))
            continue
        bad += ["%s: %s" % (f, p) for p in mesh_children_problems(k.root)]
        top = {c.name for c in k.root.children}
        bad += ["%s の根の直下に %s が無い" % (f, n) for n in NODES if n not in top]
        bad += ["%s の %s が頂点 %d > %d" % (f, n.name, len(n.vertices) // 44, MAX_VERTS)
                for n in kn5io.walk(k.root) if n.cls == 2 and len(n.vertices) // 44 > MAX_VERTS]
        if sec == "LOD_1" and not box and main_root is not None:
            bad += ["%s: %s" % (f, p) for p in same_dummy_tree(main_root, k.root)]
            bad += ["%s: %s" % (f, p) for p in rig_problems(k.root, json.loads(HARDPOINTS.read_text()))]
    return bad


def spring_problems(car, box=False):
    """animations/spring_<w>.ksanim: SPRING_<w> の 1 本の軌跡、2 コマ、Y のスケールが 伸び切り > 1 > 縮み切り、X・Z は 1。
    値は tools/csp.py と同じ式: 外装は hardpoints.spring_lengths（受けの間）、box（M1 の箱）は damper_lengths（取付アイ間）の比。"""
    s = spec.load()
    bad = []
    for w in csp.WHEELS:
        f = car / "animations" / ("spring_%s.ksanim" % w)
        if not f.is_file():
            continue
        try:
            tr = ksanim.read(f)
        except Exception as e:
            bad.append("spring_%s.ksanim を読めない: %s" % (w, e))
            continue
        if list(tr) != ["SPRING_" + w] or len(tr["SPRING_" + w]) != 2:
            bad.append("spring_%s.ksanim は SPRING_%s の 2 コマ 1 本でなければならない（実際 %s）"
                       % (w, w, {k: len(v) for k, v in tr.items()}))
            continue
        f0, f1 = tr["SPRING_" + w]
        y0, y1, _ = csp._ratios(s, w, seats=not box)
        if abs(f0.scale[1] - y0) > 1e-4 or abs(f1.scale[1] - y1) > 1e-4 or not f0.scale[1] > 1 > f1.scale[1]:
            bad.append("spring_%s.ksanim の Y のスケール %.4f/%.4f が 伸び %.4f／縮み %.4f と違う" % (w, f0.scale[1], f1.scale[1], y0, y1))
        if any(abs(fr.scale[i] - 1) > 1e-4 for fr in (f0, f1) for i in (0, 2)):
            bad.append("spring_%s.ksanim の X・Z のスケールが 1 でない" % w)
    return bad


GLASS = ("canopy_blue", "glass_light")   # 目の前にあってよい（透ける）マテリアル
CANOPY = "canopy_blue"                    # キャノピー（風防・屋根・横窓）のマテリアル
FLOOR = "INTERIOR_PLACEHOLDER"            # 外装の仮の床（運転席の縞板の 3 mm 下に残している）
INTERIOR = "interior_"                    # 運転席（M3）のマテリアルの頭
# 目の検査の決まり（運転席の依頼 02 と、運転席の作者の report.md「目の高さと前方視界」から）
EYE_HEAD = 0.10                           # 目から真上の最初の物までの最小のすき間 [m]（依頼 02: 屋根の下面から 0.10 m 以上下）
EYE_SIDE = 0.60                           # 左右の壁（内張り・キャノピー）が目からこの距離以内にある（運転席の中）[m]
EYE_BEHIND_GLASS = 0.15                   # 目がキャノピーのガラスの後端より後ろにあってよい距離 [m]（作者の目は 0.121 m 後ろ、上は不透明なカウル）
EYE_CLEAR = 0.30                          # 目から前の、ガラス以外が無い距離 [m]
EYE_CONE = [(yaw, pitch) for yaw in (-20, -10, 0, 10, 20) for pitch in (-10, -5, 0, 5)]   # 前を見る光線の向き [度]
EYE_ROAD = 20.0                           # 目から前のこの距離の路面（y = 0）が風防越しに見える [m]


def world_triangles(k):
    """主 kn5 の全メッシュの三角形を kn5 の世界座標で。[(メッシュ名, マテリアル名, (n, 3, 3) 配列)]。"""
    out = []
    for name, (n, _p, M) in _index(k.root).items():
        if n.cls != 2 or not n.indices:
            continue
        v = np.frombuffer(n.vertices, "<f4").reshape(-1, 11)[:, :3].astype("f8")
        P = v @ M[:3, :3].T + M[:3, 3]
        out.append((name, k.materials[n.matid].name, P[np.array(n.indices).reshape(-1, 3)]))
    return out


def ray_hits(tris, o, d, maxd=5.0):
    """o から d の向きの光線が当たるメッシュを近い順に [(距離, メッシュ名, マテリアル名)]（メッシュごとに最も近い 1 つ）。"""
    o, d = np.asarray(o, "f8"), np.asarray(d, "f8") / np.linalg.norm(d)
    hits = []
    for name, mat, T in tris:
        a, e1, e2 = T[:, 0], T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]
        p = np.cross(d, e2)
        det = (e1 * p).sum(1)
        ok = np.abs(det) > 1e-12
        inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
        s = o - a
        u = (s * p).sum(1) * inv
        q = np.cross(s, e1)
        v = (q * d).sum(1) * inv
        t = (e2 * q).sum(1) * inv
        h = ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-6) & (t < maxd)
        if h.any():
            hits.append((float(t[h].min()), name, mat))
    return sorted(hits)


def _dir(yaw, pitch):
    """kn5 の向き（x 左・y 上・z 前）。yaw は左が正、pitch は上が正 [度]。"""
    y, p = np.radians(yaw), np.radians(pitch)
    return np.array([np.sin(y) * np.cos(p), np.sin(p), np.cos(y) * np.cos(p)])


def eye_problems(k, eye):
    """運転席の目（car.ini の DRIVEREYES、kn5 座標）の検査。M3 で運転席の作者の目の決まりに合わせた:
    - 運転席の中: 左右はキャノピーのガラスの幅の中、前後はガラスの前端より後ろで後端から EYE_BEHIND_GLASS 以内（作者の目は後端の
      0.121 m 後ろの不透明なカウルの下）。真上の最初の物まで EYE_HEAD 以上・0.5 m 以内、真下の最初の物は運転席（interior_*）、
      左右とも EYE_SIDE 以内に壁がある。
    - 前を見る光線（EYE_CONE）はどれも EYE_CLEAR 以内にガラス以外の物に当たらない。真正面（水平）の最初の物はガラス（風防）。
    - EYE_ROAD 前の路面（y = 0）への光線は、最初にガラスを通り、そのあと車の物に当たらない（作者の report: 20 m 前は遮蔽なし。
      5 m・10 m 前はハンドルと計器のガラスに隠れるので検査しない）。"""
    eye = np.asarray(eye, "f8")
    tris = world_triangles(k)
    near = [(n, m, T) for n, m, T in tris if (np.linalg.norm(T.reshape(-1, 3) - eye, axis=1) < 3.0).any()]
    bad = []
    canopy = [T.reshape(-1, 3) for _n, m, T in tris if m == CANOPY]
    if not canopy:
        return ["キャノピー（%s）のメッシュが無い（目の位置を検査できない）" % CANOPY]
    lo, hi = np.concatenate(canopy).min(0), np.concatenate(canopy).max(0)
    if not (lo[0] < eye[0] < hi[0]) or not (lo[2] - EYE_BEHIND_GLASS < eye[2] < hi[2]) or not eye[1] < hi[1]:
        bad.append("目 %s がキャノピーのガラス %s〜%s の幅・前後（後ろへ %.2f m まで）・高さの中に無い"
                   % (np.round(eye, 3).tolist(), np.round(lo, 3).tolist(), np.round(hi, 3).tolist(), EYE_BEHIND_GLASS))
    up = ray_hits(near, eye, (0, 1, 0), 0.5)
    if not up:
        bad.append("目の真上 0.5 m に屋根が無い（キャノピーの外）")
    elif up[0][0] < EYE_HEAD:
        bad.append("目の真上 %.3f m に %s（屋根まで %.2f m 未満）" % (up[0][0], up[0][1], EYE_HEAD))
    down = ray_hits(near, eye, (0, -1, 0), 2.0)
    if not down or not down[0][2].startswith(INTERIOR):
        bad.append("目の真下の最初の物が運転席（座席・床）でない: %s" % (str(down[0][1:]) if down else "何も無い"))
    for side, d in (("左", (1, 0, 0)), ("右", (-1, 0, 0))):
        h = ray_hits(near, eye, d, EYE_SIDE)
        if not h:
            bad.append("目の%s %.2f m に壁が無い（運転席の外）" % (side, EYE_SIDE))
    for yaw, pitch in EYE_CONE:
        hs = ray_hits(near, eye, _dir(yaw, pitch), 2.0)
        solid = [h for h in hs if h[2] not in GLASS and h[0] < EYE_CLEAR]
        if solid:
            bad.append("目から yaw %d° pitch %d° の %.3f m に %s（%s）" % (yaw, pitch, solid[0][0], solid[0][1], solid[0][2]))
        if yaw == 0 and pitch == 0 and (not hs or hs[0][2] not in GLASS):
            bad.append("目の真正面（水平）の最初の物がガラスでない: %s" % (str(hs[0][1:]) if hs else "何も無い"))
    road = np.array([eye[0], 0.0, eye[2] + EYE_ROAD]) - eye
    hs = ray_hits(tris, eye, road, 4.0)
    if not hs or hs[0][2] not in GLASS or [h for h in hs if h[2] not in GLASS]:
        bad.append("目から %.0f m 前の路面が風防越しに見えない: %s" % (EYE_ROAD, [h[1:] for h in hs[:3]]))
    return bad


# 運転席（M3）: 依頼 02 の空と、kn5_axes で向け直した回転軸（ローカル Z、kn5 の世界）。値は運転席の作者の report.md を kn5 に直したもの
COCKPIT = "COCKPIT_HR"
COCKPIT_NODES = ("STEER_HR", "ARROW_RPM", "ARROW_OIL", "ARROW_TEMP", "ARROW_FUEL", "DRIVER_EYE", "SEAT_H_POINT")
COCKPIT_AXES = {"STEER_HR": cockpit_points.STEER_AXIS, "ARROW_RPM": (0.0, -0.26067, 0.96543),
                "ARROW_OIL": (0.0, -0.26067, 0.96543), "ARROW_TEMP": (0.0, -0.26067, 0.96543),
                "ARROW_FUEL": (0.0, -0.26067, 0.96543)}
AXIS_DOT_MIN = 0.9999
HIP_TOL = 0.02             # 運転手の置き場の骨（cockpit_points.DRIVER_HIP_BONE）と cockpit_points.DRIVER_HIP のずれの上限 [m]
EYE_NODE_TOL = 0.001       # DRIVEREYES と DRIVER_EYE の空のずれの上限 [m]


def cockpit_problems(root):
    """COCKPIT_HR が根の直下、依頼 02 の空がその下にある。STEER_HR・ARROW_* のローカル Z（AC の回転軸）が作者の向き、拡大なし。"""
    idx = _index(root)
    bad = []
    if COCKPIT not in idx:
        return ["%s が無い" % COCKPIT]
    if idx[COCKPIT][1] is not root:
        bad.append("%s が根の直下でない" % COCKPIT)
    for name in COCKPIT_NODES:
        if name not in idx:
            bad.append("%s が無い" % name)
            continue
        p = idx[name][1]
        while p is not None and p.name != COCKPIT:
            p = idx[p.name][1]
        if p is None:
            bad.append("%s が %s の下に無い" % (name, COCKPIT))
        if idx[name][0].cls != 1:
            bad.append("%s がダミーでない" % name)
    for name, want in COCKPIT_AXES.items():
        if name not in idx:
            continue
        W = idx[name][2]
        sc = np.linalg.norm(W[:3, :3], axis=0)
        if not np.allclose(sc, 1.0, atol=1e-4):
            bad.append("%s に拡大縮小がある（%s）" % (name, np.round(sc, 4).tolist()))
        dot = float(_unit(W[:3, 2]) @ _unit(np.array(want)))
        if dot < AXIS_DOT_MIN:
            bad.append("%s のローカル Z %s が回転軸 %s を向いていない（内積 %.5f）" % (name, np.round(W[:3, 2], 4).tolist(), want, dot))
    return bad


def instrument_problems(car, root):
    """data/analog_instruments.ini の OBJECT_NAME が主 kn5 にある。"""
    ini = car / "data" / "analog_instruments.ini"
    if not ini.is_file():
        return []
    names = {n.name for n in kn5io.walk(root)}
    return ["analog_instruments.ini の [%s] の %s が主 kn5 に無い" % (sec, v["OBJECT_NAME"])
            for sec, v in physics.read_ini(ini).items() if v.get("OBJECT_NAME") and v["OBJECT_NAME"] not in names]


def light_problems(car, k):
    """data/lights.ini と extension/ext_config.ini の灯火が、主 kn5 の light_emit のメッシュを指す（tools/lights.problems）。"""
    li, ext = car / "data" / "lights.ini", car / "extension" / "ext_config.ini"
    if not (li.is_file() and ext.is_file()):
        return []
    return lights.problems(li.read_text(encoding="utf8"), ext.read_text(encoding="utf8"), k)


def driver_kn5_path(car):
    """運転手の体の kn5（AC では content/driver/<名前>.kn5）。組み立てでは車のフォルダの隣の driver/ に置く。"""
    import driver
    return Path(car).parent / "driver" / (driver.DRIVER_NAME + ".kn5")


def _knh_worlds(path):
    """knh の骨名 -> 世界行列（行ベクトル規約: 世界 = 自分 @ 親）。"""
    import knh as knhmod
    W = {}

    def rec(n, Pm):
        W[n.name] = np.array(n.matrix, "f8").reshape(4, 4) @ Pm
        for c in n.children:
            rec(c, W[n.name])
    rec(knhmod.read(path), np.eye(4))
    return W


def driver_problems(car, root=None, driver_kn5=None):
    """自作の運転手（tools/driver.py）の検査。
    - 置き場の骨（cockpit_points.DRIVER_HIP_BONE。03c・04b（案 A）とも RIG_Center = 作者の「リグの配置点」）が、knh でも steer.ksanim の全コマでも
      cockpit_points.DRIVER_HIP の HIP_TOL 以内。主 kn5（root）に空 DRIVER_HIP が
      あれば（依頼 03c から）、その位置も cockpit_points.DRIVER_HIP と HIP_TOL 以内。
    - 運転手の kn5: driver_skeleton.BONES の骨が全部あり、余分な種類 1 のノード（骨でもメッシュの入れ物でもない）が無い。
      _L の骨（運転手の左）は kn5 の +x、_R は −x。
    - knh に全骨、steer.ksanim に全骨、driver3d.ini の MODEL NAME が運転手の kn5 のファイル名、HIDE_OBJECT の名前が kn5 にある。"""
    import driver_pose
    import driver_skeleton as sk
    car = Path(car)
    driver_kn5 = Path(driver_kn5) if driver_kn5 else driver_kn5_path(car)
    want = [n for n, _ in sk.BONES]
    hip = np.asarray(cockpit_points.DRIVER_HIP, "f8")
    bad = []
    if root is not None:
        idx = _index(root)
        if "DRIVER_HIP" in idx and np.linalg.norm(idx["DRIVER_HIP"][2][:3, 3] - hip) > HIP_TOL:
            bad.append("主 kn5 の DRIVER_HIP %s が cockpit_points.DRIVER_HIP %s と違う"
                       % (np.round(idx["DRIVER_HIP"][2][:3, 3], 4).tolist(), hip.tolist()))
    names = set()
    if not driver_kn5.is_file() or driver_kn5.stat().st_size == 0:
        bad.append("運転手の kn5 が無い／空: ../driver/%s" % driver_kn5.name)
    else:
        try:
            k = kn5io.read(driver_kn5)
        except Exception as e:
            bad.append("%s を読めない: %s" % (driver_kn5.name, e))
        else:
            got = {n.name for n in kn5io.walk(k.root) if n.cls == 1}
            names = {n.name for n in kn5io.walk(k.root)}
            bad += ["%s に骨 %s が無い" % (driver_kn5.name, n) for n in want if n not in got]
            okay = set(want) | set(sk.SKINNED_MESHES) | set(sk.HEAD_MESHES) | {sk.NECK_MESH}
            bad += ["%s に余分な種類 1 のノード %s がある" % (driver_kn5.name, n) for n in sorted(got - okay)]
            if not [n for n in want if n not in got]:
                W = driver_pose.fk(driver_pose.rest_from_kn5(driver_kn5))
                for n in want:
                    x = W[n][3, 0]
                    if (n.endswith("_L") and x <= 0) or (n.endswith("_R") and x >= 0):
                        bad.append("%s の %s が x = %.3f（_L は運転手の左 = +x、_R は −x）" % (driver_kn5.name, n, x))
    f = car / "driver_base_pos.knh"
    if f.is_file():
        try:
            W = _knh_worlds(f)
        except Exception as e:
            bad.append("driver_base_pos.knh を読めない: %s" % e)
        else:
            bad += ["driver_base_pos.knh に骨 %s が無い" % n for n in want if n not in W]
            if cockpit_points.DRIVER_HIP_BONE in W and np.linalg.norm(W[cockpit_points.DRIVER_HIP_BONE][3, :3] - hip) > HIP_TOL:
                bad.append("driver_base_pos.knh の置き場の骨（%s）%s が DRIVER_HIP %s から %.3f m"
                           % (cockpit_points.DRIVER_HIP_BONE, np.round(W[cockpit_points.DRIVER_HIP_BONE][3, :3], 3).tolist(), np.round(hip, 3).tolist(),
                              np.linalg.norm(W[cockpit_points.DRIVER_HIP_BONE][3, :3] - hip)))
    a = car / "animations" / "steer.ksanim"
    tr = None
    if a.is_file():
        try:
            tr = ksanim.read(a)
        except Exception as e:
            bad.append("steer.ksanim を読めない: %s" % e)
    if tr is not None:
        bad += ["steer.ksanim に骨 %s が無い" % n for n in want if n not in tr]
        if all(n in tr for n in want):
            far = 0
            for i in range(len(tr[cockpit_points.DRIVER_HIP_BONE])):
                Wi = driver_pose.fk({n: ksanim.to_matrix(fr[i]) for n, fr in tr.items() if n in set(want)})
                far += np.linalg.norm(Wi[cockpit_points.DRIVER_HIP_BONE][3, :3] - hip) > HIP_TOL
            if far:
                bad.append("steer.ksanim の置き場の骨（%s）が %d コマで DRIVER_HIP から %.2f m より離れている" % (cockpit_points.DRIVER_HIP_BONE, far, HIP_TOL))
    ini = car / "data" / "driver3d.ini"
    if ini.is_file():
        try:
            d3 = physics.read_ini(ini)
            name = d3["MODEL"]["NAME"]
        except Exception as e:
            bad.append("driver3d.ini を読めない: %s" % e)
        else:
            if name != driver_kn5.stem:
                bad.append("driver3d.ini の MODEL NAME=%s が運転手の kn5 の名前 %s と違う" % (name, driver_kn5.stem))
            if names:
                bad += ["driver3d.ini の [%s] NAME=%s が運転手の kn5 に無い" % (sec, v["NAME"])
                        for sec, v in d3.items() if sec.startswith("HIDE_OBJECT_") and v.get("NAME") not in names]
    return bad


def _dds_rgb(data):
    """無圧縮 A8R8G8B8 の DDS（tools/textures.py の形）の最上位ミップを (h, w, 3) の RGB で。"""
    import struct
    h, w = struct.unpack_from("<II", data, 12)
    return np.frombuffer(data, np.uint8, count=w * h * 4, offset=128).reshape(h, w, 4)[..., [2, 1, 0]]


def skin_texture_problems(car, k, box=False):
    """スキンのフォルダの DDS は、主 kn5 の同名のテクスチャを AC が差し替える。差し替えで大きさが変わるもの、
    （外装では）塗装 paint.dds が 1 色だけのもの（帯・数字が消える）を問題にする。"""
    import struct
    tex = {t.name: t.data for t in k.textures}
    bad = []
    for sk in sorted(d for d in (car / "skins").iterdir() if d.is_dir()) if (car / "skins").is_dir() else []:
        for f in sorted(sk.glob("*.dds")):
            if f.name not in tex:
                continue
            d = f.read_bytes()
            got, want = struct.unpack_from("<II", d, 12)[::-1], struct.unpack_from("<II", tex[f.name], 12)[::-1]   # (幅, 高さ)
            if got != want:
                bad.append("skins/%s/%s の大きさ %s が主 kn5 の %s と違う（AC は kn5 の絵をこれで差し替える）"
                           % (sk.name, f.name, got, want))
            if not box and f.name == "paint.dds":
                rgb = _dds_rgb(d)
                px = rgb[::max(1, rgb.shape[0] // 64), ::max(1, rgb.shape[1] // 64)].reshape(-1, 3)
                if len(np.unique(px, axis=0)) <= 1:
                    bad.append("skins/%s/paint.dds が 1 色だけ（塗装の帯・数字が消える）" % sk.name)
    return bad


def _sha(b):
    return hashlib.sha256(b).hexdigest()


@functools.lru_cache(maxsize=4)
def borrowed_hashes(root=BORROWED):
    """{SHA256: 出どころ}。refs/borrowed のファイルと、data.acd の中のファイル（tools/acd.py で開く。鍵は親フォルダの名前）。
    0 バイトのファイルは除く（quattro の空の rto。一致しても借り物の印にならない）。root が無ければ空。"""
    import acd
    root = Path(root)
    out = {}
    if not root.is_dir():
        return out
    for f in sorted(root.rglob("*")):
        if not f.is_file():
            continue
        b = f.read_bytes()
        if b:
            out.setdefault(_sha(b), str(f.relative_to(root)))
        if f.name == "data.acd":
            for nm, d in acd.read_acd(f, f.parent.name):
                if d:
                    out.setdefault(_sha(d), "%s/data.acd:%s" % (f.parent.name, nm))
    return out


def release_problems(car, warnings=None, zip_path=None, borrowed=None):
    """配る物の検査（2026-11-30、配布の準備）:
    - readme.txt が車のフォルダにある（必須ファイルの検査 FIXED でも見る）。zip があれば、zip の直下にもある。
    - 借り物のファイル（refs/borrowed と、その data.acd の中身）と SHA256 が同じファイルが、車のフォルダ・運転手の kn5・zip に無い。
      照合先が無ければ warnings に書く（黙って合格にしない）。
    - ui の説明（ui_car.json・ui_skin.json）と readme.txt に、配布できない前提の文言（readme.FORBIDDEN）が無い。
    zip_path の既定は <car_dir>.zip（assemble.py の置き場）。無ければ zip の中は見ない。"""
    car = Path(car)
    bad = []
    zp = Path(zip_path) if zip_path else car.parent / (car.name + ".zip")
    files = {str(f.relative_to(car)): f.read_bytes() for f in sorted(car.rglob("*")) if f.is_file()}
    files.update({"../driver/" + f.name: f.read_bytes() for f in sorted((car.parent / "driver").glob("*.kn5"))})
    if zp.is_file():
        with zipfile.ZipFile(zp) as z:
            names = [n for n in z.namelist() if not n.endswith("/")]
            files.update({"zip:" + n: z.read(n) for n in names})
        if readme.NAME not in names:
            bad.append("zip の直下に %s が無い: %s" % (readme.NAME, zp.name))
        if "content/cars/%s/%s" % (car.name, readme.NAME) not in names:
            bad.append("zip の車のフォルダに %s が無い: %s" % (readme.NAME, zp.name))
    table = borrowed_hashes() if borrowed is None else borrowed
    if not table and warnings is not None:
        warnings.append("借り物のファイルの照合先（%s）が無いので、SHA256 の照合をしていない" % BORROWED)
    bad += ["借り物と同じファイル: %s（%s と SHA256 が同じ）" % (n, table[_sha(b)]) for n, b in files.items() if _sha(b) in table]
    texts = [car / "ui" / "ui_car.json", car / readme.NAME] + sorted((car / "skins").glob("*/ui_skin.json"))
    for f in texts:
        if f.is_file():
            t = f.read_text(encoding="utf-8-sig")
            bad += ["%s に「%s」が残っている（配布できる前提の文にする）" % (f.relative_to(car), w) for w in readme.FORBIDDEN if w in t]
    return bad


def validate(car_dir, warnings=None, box=False):
    """問題のリストを返す。warnings（list）を渡すと、M1_ABSENT のうち無いものを 1 行で追記する（合否には影響しない）。
    box=True は M1 の箱のビルド（足まわりの規約・LOD B の検査を外す）。"""
    car = Path(car_dir)
    bad = []
    if not car.is_dir():
        return ["フォルダが無い: %s" % car]
    for f in FIXED + ["data/" + n for n in data_files()]:
        if not (car / f).is_file():
            bad.append("無い: " + f)
    if warnings is not None:
        gone = sorted(f for f in M1_ABSENT if not (car / f).is_file())
        if gone:
            warnings.append("3 台の動く車に共通だがこのビルドには無い: " + ", ".join(gone))
    if (car / "data.acd").exists():
        bad.append("data.acd がある（M1 は展開した data/ を使う）")
    defs = json.loads(MATERIALS.read_text())
    main_root = None
    for kn in (MAIN, "collider.kn5"):
        if (car / kn).is_file():
            try:
                k = kn5io.read(car / kn)
            except Exception as e:
                bad.append("%s を読めない: %s" % (kn, e))
                continue
            nodes = list(kn5io.walk(k.root))
            if kn == MAIN:
                main_root = k.root
                names = {n.name for n in nodes}
                bad += ["%s に %s が無い" % (kn, n) for n in NODES + tuple("SPRING_" + w for w in csp.WHEELS) if n not in names]
                bad += ["%s: %s" % (kn, p) for p in material_problems(k, defs)]
                bad += skin_texture_problems(car, k, box)
                if not box:
                    bad += ["%s: %s" % (kn, p) for p in rig_problems(k.root, json.loads(HARDPOINTS.read_text()))]
                    bad += ["%s: %s" % (kn, p) for p in two_sided_problems(k)]
                    ini = car / "data" / "car.ini"
                    if ini.is_file():
                        try:
                            eye = [float(x) for x in physics.read_ini(ini)["GRAPHICS"]["DRIVEREYES"].split(",")]
                        except (KeyError, ValueError) as e:
                            bad.append("data/car.ini の [GRAPHICS] DRIVEREYES を読めない: %r" % e)
                        else:
                            bad += ["DRIVEREYES: %s" % p for p in eye_problems(k, eye)]
                            idx = _index(k.root)
                            if "DRIVER_EYE" in idx and np.linalg.norm(idx["DRIVER_EYE"][2][:3, 3] - eye) > EYE_NODE_TOL:
                                bad.append("DRIVEREYES %s が運転席の DRIVER_EYE %s と違う" % (eye, idx["DRIVER_EYE"][2][:3, 3].tolist()))
                    bad += ["%s: %s" % (kn, p) for p in cockpit_problems(k.root)]
                    bad += instrument_problems(car, k.root)
                    bad += light_problems(car, k)
            bad += ["%s: %s" % (kn, p) for p in mesh_children_problems(k.root)]
            if kn == "collider.kn5":
                bad += collider_problems(k.root)
            for n in nodes:
                nv = len(n.vertices) // 44
                if n.cls == 2 and nv > MAX_VERTS:
                    bad.append("%s の %s が頂点 %d > %d" % (kn, n.name, nv, MAX_VERTS))
    bad += driver_problems(car, main_root)
    bad += lod_problems(car, main_root, box)
    bad += spring_problems(car, box)
    skins = [d for d in (car / "skins").iterdir() if d.is_dir()] if (car / "skins").is_dir() else []
    if not skins:
        bad.append("skins/ にスキンが 1 つも無い")
    for s in skins:
        bad += ["無い: skins/%s/%s" % (s.name, f) for f in SKIN_FILES if not (s / f).is_file()]
    ui = car / "ui" / "ui_car.json"
    if ui.is_file():
        try:
            json.loads(ui.read_text(encoding="utf8"))
        except Exception as e:
            bad.append("ui_car.json が JSON でない: %s" % e)
    bad += release_problems(car, warnings)
    return bad


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if a != "--box"]      # --box: M1 の箱のビルド（足まわりの規約の検査を外す）
    d = args[0] if args else str(paths.BUILD)
    warns = []
    problems = validate(d, warns, box="--box" in sys.argv[1:])
    for w in warns:
        print("WARN: " + w)
    if problems:
        print("\n".join("NG " + p for p in problems))
        sys.exit(1)
    print("OK")
