"""M2-1・M3: 外装（design/exterior/dash_emperor_exterior.blend）と運転席（design/cockpit/dash_emperor_cockpit.blend）をゲームの形に組む。
assemble を 1 回だけ走らせて全部を見る。"""
import json
import struct
from pathlib import Path

import numpy as np
import pytest

import assemble
import csp
import hardpoints
import kn5io
import ksanim
import lights
import paths
import physics
import spec
import textures
import validate

ROOT = Path(__file__).resolve().parent.parent
HAVE_BLENDER = bool(paths.BLENDER and Path(paths.BLENDER).exists())
HAVE_SOUND = (ROOT / "audio" / "build" / (paths.CAR_NAME + ".bank")).exists()   # 自作の bank（git に入っている。tools/fmod_build.py）
WHEELS = ("LF", "RF", "LR", "RR")
TARGETS = {"b": 80000, "c": 25000, "d": 6000}     # 外装の目安。B は運転席の COCKPIT_B を足す
COCKPIT_B = 8000


# 2026-11-29 車全体を 1.30 倍にした（tools/spec.json の scale、docs/progress/m3_scale_study.md）。×1.30 の外装（依頼 04、6ecd933）と
# 人の大きさの運転席（依頼 04b の案 A、7d09062）が届き、cockpit_points を 04b に直したので、運転席待ちの xfail(strict) の印は外した。


DESIGN = ROOT / "design" / "exterior"
COCKPIT_DESIGN = ROOT / "design" / "cockpit"
HASHES = {}


def design_hashes():
    import hashlib
    return {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
            for d in (DESIGN, COCKPIT_DESIGN) for p in sorted(d.rglob("*")) if p.is_file()}


@pytest.fixture(scope="module")
def built(tmp_path_factory):
    if not (HAVE_BLENDER and HAVE_SOUND):
        pytest.skip("Blender or audio/build bank missing")
    out = tmp_path_factory.mktemp("ext") / paths.CAR_NAME
    HASHES["before"] = design_hashes()
    assemble.assemble(out, zip_path=None, model="exterior")
    HASHES["after"] = design_hashes()
    return out


def read(built, name):
    return kn5io.read(built / name)


def tris(k):
    return sum(len(n.indices) // 3 for n in kn5io.walk(k.root) if n.cls == 2)


def test_hardpoints_json_is_the_table():
    """validate が見る design/hardpoints.json は、物理（suspensions.ini）が使う hardpoints.table と同じ値。"""
    hp = json.loads((ROOT / "design" / "hardpoints.json").read_text())
    t = hardpoints.table(spec.load())
    s = spec.load()
    for w in WHEELS:
        assert hp["wheels"][w]["wheel_centre"] == pytest.approx(list(hardpoints.wheel_centre(s, w)), abs=1e-9)
        for k, v in t[w].items():
            assert hp["wheels"][w]["points"][k] == pytest.approx(list(v), abs=1e-9), (w, k)


def test_validate_clean(built):
    """外装 01b（下げたダンパーの表、ばねは受けの間）で、足まわりの規約を含めて validate が通る。"""
    warns = []
    assert validate.validate(built, warns) == []


def test_every_part_points_at_its_dir(built):
    """静止で、全部品（4 輪 × 6）の kn5 ローカル +X が DIR_ を向く（内積 > 0.99）。主 kn5 と LOD B の両方。"""
    for name in (paths.CAR_NAME + ".kn5", "dash_emperor_lod_b.kn5"):
        d = validate.rig_dots(read(built, name).root)
        assert sorted(d) == sorted("%s_%s" % (p, w) for w in WHEELS for p in validate.rig_parts(w)), name
        assert min(d.values()) > 0.99, (name, min(d, key=d.get), min(d.values()))


def test_dir_nodes_survive_export(built):
    """中身の無い DIR_ ダミーが書き出しで消えない（M1 の Review Focus 3）。A・B は 24 個、C・D は溶接したので 0 個。"""
    want = sorted("DIR_%s_%s" % (p, w) for w in WHEELS for p in validate.rig_parts(w))
    for name, n in ((paths.CAR_NAME + ".kn5", 24), ("dash_emperor_lod_b.kn5", 24),
                    ("dash_emperor_lod_c.kn5", 0), ("dash_emperor_lod_d.kn5", 0)):
        got = sorted(x.name for x in kn5io.walk(read(built, name).root) if x.name.startswith("DIR_"))
        assert len(got) == n and (n == 0 or got == want), name


def test_lods(built):
    L = physics.read_ini(built / "data" / "lods.ini")
    assert [L["LOD_%d" % i]["FILE"] for i in range(4)] == [f for f, _, _ in physics.EXTERIOR_LODS]
    a = read(built, paths.CAR_NAME + ".kn5")
    assert 200000 < tris(a) <= 300000
    for lod, target in TARGETS.items():
        k = read(built, "dash_emperor_lod_%s.kn5" % lod)
        target += COCKPIT_B if lod == "b" else 0
        assert abs(tris(k) - target) <= target * 0.10, (lod, tris(k))
        assert k.textures == []                                    # 主 kn5 のテクスチャを名前で使う
        top = {c.name for c in k.root.children}
        assert set(validate.NODES) <= top, lod
        assert not validate.mesh_children_problems(k.root)
    assert validate.same_dummy_tree(a.root, read(built, "dash_emperor_lod_b.kn5").root) == []


def test_paint_texture_from_exterior(built):
    """塗装は外装にパックされた絵（既定の 64px の単色ではない）。2048x2048 のミップ付き DDS。"""
    k = read(built, paths.CAR_NAME + ".kn5")
    tex = {t.name: t.data for t in k.textures}
    d = tex["paint.dds"]
    h, w = struct.unpack_from("<II", d, 12)
    assert (w, h) == (2048, 2048)
    assert d != textures.dds_bytes(*textures.DEFAULTS["paint.dds"])
    px = np.frombuffer(d, np.uint8, count=2048 * 2048 * 4, offset=128).reshape(-1, 4)
    assert len(np.unique(px[::997], axis=0)) > 8                    # 帯・数字の色がある


def test_no_photography_objects(built):
    names = {n.name for n in kn5io.walk(read(built, paths.CAR_NAME + ".kn5").root)}
    assert not [n for n in names if n.startswith(("Camera_",)) or n in ("Front fill", "Overhead softbox", "Rear strip", "Wheel bounce")]
    assert "INTERIOR_PLACEHOLDER" in names
    for side in "LR":
        for kind in ("HEAD", "TAIL", "BRAKE", "REVERSE"):
            assert "LIGHT_%s_%s" % (kind, side) in names


def test_collider_from_exterior(built):
    k = read(built, "collider.kn5")
    meshes = [n for n in kn5io.walk(k.root) if n.cls == 2]
    assert len(meshes) == 1 and len(meshes[0].indices) // 3 <= 200
    assert validate.collider_problems(k.root) == []
    v = np.frombuffer(meshes[0].vertices, "<f4").reshape(-1, 11)[:, :3]
    lo, hi = v.min(0), v.max(0)
    assert hi[2] - lo[2] == pytest.approx(spec.load()["length"], abs=0.05)   # kn5 の z が前後
    s = spec.load()
    assert lo[1] > 0.15 * spec.scale() and hi[1] <= s["height"] + 0.001      # 床より上、翼端板の上端まで（倍率 1 で 0.15・1.40）
    assert np.abs(v[:, 0]).max() < s["width"] / 2                             # 後輪の外側（全幅/2、倍率 1 で 0.775）より内


def test_spring_ksanim_from_exterior(built):
    """ばねの ksanim は外装の SPRING_<w> の静止の行列から作る（2 コマ、Y が 伸び切り／縮み切り）。
    外装 01b からコイルは受けの間なので、Y は受けの間の長さの比（静止 倍率 1 で 前 0.223283・後 0.219804、拡大後は K 倍。比は同じ）。"""
    s = spec.load()
    nodes = {n.name: n for n in kn5io.walk(read(built, paths.CAR_NAME + ".kn5").root)}
    assert (built / "extension" / "ext_config.ini").read_text(encoding="utf8") == csp.ext_config(
        lights_text=lights.ext_config_for(built / (paths.CAR_NAME + ".kn5")))        # M4 から外装は灯火の節を足す
    for w in WHEELS:
        f0, f1 = ksanim.read(built / "animations" / ("spring_%s.ksanim" % w))["SPRING_" + w]
        rest = ksanim.from_matrix(np.array(nodes["SPRING_" + w].matrix).reshape(4, 4))
        bump, mid, droop = hardpoints.spring_lengths(s, w)
        assert mid == pytest.approx({"F": 0.223283, "R": 0.219804}[w[1]] * spec.scale(), abs=1e-5)
        assert f0.scale[1] == pytest.approx(droop / mid, abs=1e-4) and f1.scale[1] == pytest.approx(bump / mid, abs=1e-4)
        assert f0.scale[1] == pytest.approx({"F": 1.2069, "R": 1.1818}[w[1]], abs=1e-4)
        assert f1.scale[1] == pytest.approx({"F": 0.7751, "R": 0.7854}[w[1]], abs=1e-4)
        loc = np.array(nodes["SPRING_" + w].matrix, "f8").reshape(4, 4).T          # 親 DAMPER_TOP_<w> から見た行列
        assert loc[:3, 3] == pytest.approx([hardpoints.SPRING_SEAT_TOP, 0, 0], abs=1e-3), w   # 原点は親の +X（軸）の 0.072
        assert np.dot(loc[:3, 1], [1, 0, 0]) == pytest.approx(1.0, abs=1e-3), w             # ばねの Y = 親の +X
        for fr in (f0, f1):
            assert np.allclose(fr.pos, rest.pos, atol=1e-4)
            assert abs(np.dot(fr.rot, rest.rot)) == pytest.approx(1.0, abs=1e-4)


def test_design_files_untouched(built):
    """外装・運転席の作者のファイル（design/exterior/・design/cockpit/ の全ファイル）を組み立てで書き換えない・増やさない。"""
    assert HASHES["before"] == HASHES["after"]


def test_transparent_flags(built):
    """半透明のマテリアル（blend=1: canopy_blue・glass_light・計器のガラス interior_gauge_crystal、依頼 04e の赤いレンズ glass_light_red と
    ヘッドライトの反射鏡 glass_head_reflector）のメッシュは transparent=1・cast=1（動いている MOD と同じ）。ほかは 0。"""
    k = read(built, paths.CAR_NAME + ".kn5")
    seen = set()
    for n in kn5io.walk(k.root):
        if n.cls == 2:
            m = k.materials[n.matid]
            assert n.transparent == (1 if m.blend else 0), (n.name, m.name)
            if m.blend:
                seen.add(m.name); assert n.cast == 1, n.name
    assert seen == {"canopy_blue", "glass_light", "interior_gauge_crystal", "glass_light_red", "glass_head_reflector"}


def test_lod_keeps_shape(built):
    """LOD でも塗装のメッシュ（帯と数字の UV）は削らない。B・C・D の外形（外接箱）は A と 2 cm（倍率 1。拡大後は K 倍の 2.6 cm）以内
    （C・D はタイヤのブロック（深さ 倍率 1 で約 18 mm、拡大後 約 23 mm）を捨てるので、接地面がその分だけ上がる）。"""
    def paint_tris(k):
        return {n.name: len(n.indices) // 3 for n in kn5io.walk(k.root) if n.cls == 2 and k.materials[n.matid].name == "paint"}

    def bbox(k):
        idx = validate._index(k.root)
        pts = [np.frombuffer(n.vertices, "<f4").reshape(-1, 11)[:, :3] @ W[:3, :3].T + W[:3, 3]
               for n, _, W in idx.values() if n.cls == 2 and len(n.vertices)]
        P = np.vstack(pts)
        return P.min(0), P.max(0)
    a = read(built, paths.CAR_NAME + ".kn5")
    pa, (alo, ahi) = paint_tris(a), bbox(a)
    for lod in "bcd":
        k = read(built, "dash_emperor_lod_%s.kn5" % lod)
        assert paint_tris(k) == pa, lod
        lo, hi = bbox(k)
        tol = 0.02 * spec.scale()
        assert np.allclose(lo, alo, atol=tol) and np.allclose(hi, ahi, atol=tol), (lod, lo, hi, alo, ahi)


def test_lod_keeps_glass(built):
    """ガラス（canopy_blue・glass_light、依頼 04e の glass_light_red・glass_head_reflector）のメッシュは C・D でも捨てない（paint・LIGHT_* と
    同じ保護。形は削ってよいが 12 三角形以上残す）。04e で尾灯のレンズ 1 つが 6 区画に分かれ、反射鏡がガラスになって 9 → 15。"""
    def glass_tris(k):
        return {n.name: len(n.indices) // 3 for n in kn5io.walk(k.root)
                if n.cls == 2 and k.materials[n.matid].name in ("canopy_blue", "glass_light", "glass_light_red", "glass_head_reflector")}
    ga = glass_tris(read(built, paths.CAR_NAME + ".kn5"))
    assert len(ga) == 15
    for lod in "bcd":
        g = glass_tris(read(built, "dash_emperor_lod_%s.kn5" % lod))
        assert set(g) == set(ga) and all(v >= 12 for v in g.values()), (lod, g)


def test_probe_body_list_is_in_sync(built):
    """EmperorProbe.lua の BODY_MESHES は外装 kn5 から決めた名前（tools/probe_bodies.py）と同じで、車輪・足まわりを含まない。"""
    import probe_bodies
    names = probe_bodies.body_meshes(built / (paths.CAR_NAME + ".kn5"))
    assert 40 <= len(names) <= 60
    text = probe_bodies.LUA.read_text()
    assert probe_bodies.block(names) in text
    assert not any(n.startswith(("TyreCarcass_", "SteelRim_", "TreadBlocks_", "Wishbone", "LIGHT_")) or n.endswith(("_LF", "_LR", "_RF", "_RR"))
                   for n in names)


def small_rgb(rgb, n=64):
    from PIL import Image
    return np.asarray(Image.fromarray(np.ascontiguousarray(rgb)).resize((n, n), Image.BOX), np.float64)


def test_skin_paint_is_the_livery(built):
    """ゲームで見える塗装はスキンの paint.dds（主 kn5 の同名の絵を AC が差し替える）。2026-11-29 の試走は、ここが
    64px の橙 1 色で、帯・数字・白地が全部消えていた。スキンの paint.dds は主 kn5 と同じバイト列で、縮めると外装の
    paint_livery.png と同じ絵（1 色ではなく、白地・赤・黄・黒の数字がある）。"""
    from PIL import Image
    kn5_paint = {t.name: t.data for t in read(built, paths.CAR_NAME + ".kn5").textures}["paint.dds"]
    ref = small_rgb(np.asarray(Image.open(DESIGN / "paint_livery.png").convert("RGB")))
    skins = sorted(d for d in (built / "skins").iterdir() if d.is_dir())
    assert skins
    for sk in skins:
        d = (sk / "paint.dds").read_bytes()
        assert d == kn5_paint, sk.name
        got = small_rgb(validate._dds_rgb(d))
        assert np.abs(got - ref).mean() < 2.0, (sk.name, np.abs(got - ref).mean())
        assert got.reshape(-1, 3).std(0).min() > 20, sk.name                   # 1 色ではない
        px = got.reshape(-1, 3)
        white = ((px > 215).all(1)).mean()
        red = ((px[:, 0] > 150) & (px[:, 1] < 80) & (px[:, 2] < 80)).mean()
        dark = (px.max(1) < 70).mean()
        assert white > 0.3 and red > 0.01, (sk.name, white, red)               # 白地と赤い帯
        assert dark > 0.0005, sk.name                                          # 黒い数字（496・1）
    assert validate.skin_texture_problems(built, read(built, paths.CAR_NAME + ".kn5")) == []


def test_driver_eye_inside_canopy(built):
    """運転席の目（car.ini の DRIVEREYES）は運転席の作者の DRIVER_EYE（主 kn5 の空と 1 mm 以内）。運転席の中（真上の最初の物まで
    0.10 m 以上、真下は座席、左右に壁）で、前 0.3 m にガラス以外の物が無く、真正面と 20 m 前の路面は風防越しに見える。
    2026-11-29 の試走は M1 の箱の目 (0, 1.10, -0.10) のままで、屋根の上の吸気スクープの中から見ていた（1.30 倍の車でもこの目は落ちる）。dash_cam も目と一緒に動く。"""
    ini = physics.read_ini(built / "data" / "car.ini")
    eye = [float(x) for x in ini["GRAPHICS"]["DRIVEREYES"].split(",")]
    k = read(built, paths.CAR_NAME + ".kn5")
    idx = validate._index(k.root)
    assert np.allclose(eye, idx["DRIVER_EYE"][2][:3, 3], atol=0.001)
    import cockpit_points
    assert np.allclose(eye, cockpit_points.DRIVER_EYE, atol=1e-5)      # car.ini は 5 桁
    assert validate.eye_problems(k, eye) == []
    tris = validate.world_triangles(k)
    up = validate.ray_hits(tris, eye, (0, 1, 0), 0.5)
    assert up[0][0] == pytest.approx(0.163, abs=0.003) and up[0][1] == "Intake moulding"     # 作者の report（依頼 04b）: 鉛直に 162.97 mm
    down = validate.ray_hits(tris, eye, (0, -1, 0), 2.0)
    assert down[0][2].startswith("interior_") and down[0][1].startswith("Bucket")
    ahead = validate.ray_hits(tris, eye, validate._dir(0, 0))
    assert ahead and ahead[0][1] == "Formed windscreen" and not [h for h in ahead if h[0] < 0.3 and h[2] not in validate.GLASS]
    # M1 の箱の目 (0, 1.1, −0.1) は落ちる（検査が空振りでない）。1.30 倍の車ではスクープの中ではなく計器盤の縁の高さに来て、
    # 真正面が計器盤の縁・20 m 前の路面が回転計に隠れる
    old = validate.eye_problems(k, physics.PHYS["eye"])
    assert any("真正面" in p and "ガラスでない" in p for p in old) and any("20 m 前の路面" in p for p in old), old
    dash = [float(x) for x in physics.read_ini(built / "data" / "dash_cam.ini")["DASH_CAM"]["POS"].split(",")]
    assert np.allclose(dash, [eye[0], eye[1], eye[2] + 0.04])


COCKPIT_NODES = ("STEER_HR", "ARROW_RPM", "ARROW_OIL", "ARROW_TEMP", "ARROW_FUEL", "DRIVER_EYE", "SEAT_H_POINT")


def test_cockpit_nodes(built):
    """COCKPIT_HR は根の直下（原点・回転なし）、依頼 02 の空はすべてその下。STEER_HR・ARROW_* の位置は作者の report.md の値（kn5 に直したもの）。"""
    k = read(built, paths.CAR_NAME + ".kn5")
    idx = validate._index(k.root)
    assert validate.cockpit_problems(k.root) == []
    assert idx["COCKPIT_HR"][1] is k.root and np.allclose(idx["COCKPIT_HR"][2], np.eye(4))
    import cockpit_points as cp
    want = {"STEER_HR": cp.STEER_HUB, "ARROW_RPM": cp.kn5(0, 0.552631, 1.031375), "ARROW_OIL": cp.kn5(-0.11, 0.549763, 1.020755),
            "ARROW_TEMP": cp.kn5(0.11, 0.549763, 1.020755), "ARROW_FUEL": cp.kn5(0.307, 0.553673, 1.035237),
            "DRIVER_EYE": cp.DRIVER_EYE, "SEAT_H_POINT": cp.SEAT_H_POINT, "DRIVER_HIP": cp.DRIVER_HIP}   # 作者の report.md「依頼 04b」の表の案 A
    for n, p in want.items():
        assert np.allclose(idx[n][2][:3, 3], p, atol=1e-4), (n, idx[n][2][:3, 3])
    for n in ("STEER_HR",) + tuple(x for x in COCKPIT_NODES if x.startswith("ARROW_")):
        kids = idx[n][0].children
        assert kids and all(c.cls == 2 for c in kids), n                  # ハンドル・針のメッシュはこの空の子
    assert validate.mesh_children_problems(k.root) == []


def test_cockpit_axes(built):
    """AC が回すローカル Z（kn5_axes で向け直した後）: STEER_HR はコラムの奥向き（依頼 04b の案 A: kn5 (0, −0.078459, 0.996917)、下へ 4.5°）、
    ARROW_* は文字盤の法線の奥向き（(0, −0.26067, 0.96543)）。どれも運転手から遠ざかる（+z が前）ので、+角度 が運転手から見て時計回り。
    LOD B でも同じ。軸を向け直しても、子（ハンドル・針のメッシュ）の世界の位置は .blend と同じ（ハンドルのハブは STEER_HR の原点の前後 6 cm 以内）。"""
    for name in (paths.CAR_NAME + ".kn5", "dash_emperor_lod_b.kn5"):
        idx = validate._index(read(built, name).root)
        for n, want in validate.COCKPIT_AXES.items():
            W = idx[n][2]
            assert W[:3, 2] == pytest.approx(want, abs=1e-4), (name, n, W[:3, 2])
            assert W[2, 2] > 0.45 and np.linalg.det(W[:3, :3]) == pytest.approx(1.0, abs=1e-5)     # 運転手から遠ざかる向き
    idx = validate._index(read(built, paths.CAR_NAME + ".kn5").root)
    W = idx["STEER_HR"][2]
    rim = [c for c in idx["STEER_HR"][0].children if "hide grip" in c.name]
    v = np.frombuffer(rim[0].vertices, "<f4").reshape(-1, 11)[:, :3].astype("f8")
    assert abs(v[:, 2].mean()) < 0.06                                       # リムはハブの面のまわり（ローカル Z ≈ 0）
    assert np.sqrt((v[:, :2] ** 2).sum(1)).max() == pytest.approx(0.175, abs=0.003)   # 外径 0.350 m（ローカル XY 面の中の円）


def test_cockpit_limits(built):
    """依頼 02 の上限: 運転席 7 万三角形以下・外装と合わせて 30 万以下・1 メッシュの頂点 6 万以下。運転席のマテリアルは interior_*
    で、どれも txDiffuse のテクスチャが主 kn5 に入っている（文字盤は作者のパック画像、革・布・ベルト・ヘアラインは濃淡を色にした絵）。"""
    k = read(built, paths.CAR_NAME + ".kn5")
    idx = validate._index(k.root)
    cockpit = []
    stack = [idx["COCKPIT_HR"][0]]
    while stack:
        n = stack.pop(); stack += n.children
        if n.cls == 2:
            cockpit.append(n)
    ct = sum(len(n.indices) // 3 for n in cockpit)
    assert 60000 < ct <= 70000 and tris(k) <= 300000
    assert max(len(n.vertices) // 44 for n in cockpit) <= 60000
    mats = {k.materials[n.matid].name for n in cockpit}
    assert len(mats) == 27 and all(m.startswith("interior_") for m in mats)
    tex = {t.name: t.data for t in k.textures}
    for m in k.materials:
        if m.name.startswith("interior_"):
            assert m.shader == "ksPerPixel" and m.tex[0][0] == "txDiffuse" and m.tex[0][2] in tex, m.name
    face = next(m for m in k.materials if m.name == "interior_gauge_face")
    assert face.tex[0][2] == "interior_dial_print.dds" and struct.unpack_from("<II", tex[face.tex[0][2]], 12) == (1280, 1280)
    leather = validate._dds_rgb(tex["interior_leather.dds"]).reshape(-1, 3)
    assert leather.shape[0] == 256 * 256 and leather.mean() < 60                    # 黒い革（灰色の凹凸の絵そのままではない）
    belt = validate._dds_rgb(tex["interior_webbing.dds"]).reshape(-1, 3).mean(0)
    assert belt[0] > 100 and belt[1] < 40                                         # 赤いベルト


def test_cockpit_lods(built):
    """LOD B は運転席を COCKPIT_B（8,000）の目安まで削って残す。C・D には運転席のメッシュが無い（Kunos でも COCKPIT_HR は A だけ）。"""
    def cockpit_tris(k):
        idx = validate._index(k.root)
        if "COCKPIT_HR" not in idx:
            return 0
        out, stack = 0, [idx["COCKPIT_HR"][0]]
        while stack:
            n = stack.pop(); stack += n.children
            out += len(n.indices) // 3 if n.cls == 2 else 0
        return out
    b = cockpit_tris(read(built, "dash_emperor_lod_b.kn5"))
    assert abs(b - COCKPIT_B) <= COCKPIT_B * 0.10, b
    for lod in "cd":
        k = read(built, "dash_emperor_lod_%s.kn5" % lod)
        assert cockpit_tris(k) == 0
        assert not [n for n in kn5io.walk(k.root) if n.cls == 2 and k.materials[n.matid].name.startswith("interior_")]


def test_analog_instruments_match_nodes(built):
    """analog_instruments.ini の針は主 kn5 にある（ARROW_RPM・ARROW_TEMP・ARROW_FUEL）。油圧（ARROW_OIL）は AC に項目が無いので静止のまま。"""
    a = physics.read_ini(built / "data" / "analog_instruments.ini")
    assert {v["OBJECT_NAME"] for v in a.values()} == {"ARROW_RPM", "ARROW_TEMP", "ARROW_FUEL"}
    assert validate.instrument_problems(built, read(built, paths.CAR_NAME + ".kn5").root) == []


def test_lights_point_at_kn5(built):
    """M4: data/lights.ini と ext_config.ini の灯火の節が、主 kn5 の light_emit のメッシュ（LIGHT_HEAD/TAIL/BRAKE/REVERSE の 8 つ）と
    計器 4 つの文字盤・針（interior_gauge_face・interior_gauge_pointer）を指し、
    ヘッドライトの光源はレンズの前。遠くで灯火が消えないよう、LOD B/C/D にも同じ名前の light_emit のメッシュがある。"""
    li = (built / "data" / "lights.ini").read_text(encoding="utf8")
    ext = (built / "extension" / "ext_config.ini").read_text(encoding="utf8")
    for name in (paths.CAR_NAME + ".kn5", "dash_emperor_lod_b.kn5", "dash_emperor_lod_c.kn5", "dash_emperor_lod_d.kn5"):
        k = read(built, name)
        if name == paths.CAR_NAME + ".kn5":
            assert lights.problems(li, ext, k) == []
        meshes = {n.name: k.materials[n.matid].name for n in kn5io.walk(k.root) if n.cls == 2}
        assert {n: meshes.get(n) for n in lights.ALL_NODES} == {n: "light_emit" for n in lights.ALL_NODES}, name
        assert {n: meshes.get(n) for n in lights.LENSES} == {n: lights.MATERIAL[n] for n in lights.LENSES}, name   # 04e のレンズ
    for name in (paths.CAR_NAME + ".kn5", "dash_emperor_lod_b.kn5"):        # 計器の照明（運転席は LOD B まで）
        k = read(built, name)
        meshes = {n.name: k.materials[n.matid].name for n in kn5io.walk(k.root) if n.cls == 2}
        assert {n: meshes.get(n) for n in lights.GAUGE_NODES} == {n: lights.MATERIAL[n] for n in lights.GAUGE_NODES}, name
    names = {(f, s, n) for f, s, n in lights.referenced_names(li, ext)}
    assert {n for f, s, n in names if s.startswith(("BRAKE_", "EMISSIVE_BRAKE_"))} == set(lights.BRAKE + lights.BRAKE_LENS)
    assert "[LIGHT_HEADLIGHT_1]" in ext and ext.index("[WHEEL_RR]") < ext.index("[BASIC]")


def test_driver_seated(built):
    """自作の運転手: 置き場の骨（DRIVER_HIP_BONE = RIG_Center）は knh でも steer.ksanim の全コマでも cockpit_points.DRIVER_HIP の 2 cm 以内（validate）。
    モデルの目は DRIVEREYES の 1 mm 以内、ヘルメットの中心はそこから cockpit_points.EYE_IN_HELMET だけ戻した点。
    借り物のファイルは git に入れていない。"""
    import subprocess
    import cockpit_points
    import driver
    import driver_eye
    import driver_posed
    k = read(built, paths.CAR_NAME + ".kn5")
    assert validate.driver_problems(built, k.root) == []
    W = driver_posed.seated_worlds(built / "driver_base_pos.knh")
    assert np.linalg.norm(W[cockpit_points.DRIVER_HIP_BONE][3, :3] - cockpit_points.DRIVER_HIP) < 1e-5
    kd = kn5io.read(built.parent / "driver" / (driver.DRIVER_NAME + ".kn5"))
    eye = [float(x) for x in physics.read_ini(built / "data" / "car.ini")["GRAPHICS"]["DRIVEREYES"].split(",")]
    assert np.linalg.norm(driver_eye.model_eye(kd, W) - eye) < 0.001
    assert np.linalg.norm(driver_eye.helmet_center(kd, W) - (np.array(eye) - cockpit_points.EYE_IN_HELMET)) < 0.001
    d3 = physics.read_ini(built / "data" / "driver3d.ini")
    assert d3["MODEL"]["NAME"] == driver.DRIVER_NAME and d3["STEER_ANIMATION"]["LOCK"] == "270"    # PHYS["steer_lock_wheel"]（driver.STEER_ANIM_LOCK_DEG）
    assert d3["HIDE_OBJECT_0"]["NAME"] == "DRIVER:HELMET"
    tracked = subprocess.run(["git", "ls-files", "refs/borrowed"], cwd=ROOT, capture_output=True, text=True).stdout
    assert tracked.strip() == ""


def test_steer_arms_clear_cockpit(built):
    """組み立てた steer.ksanim（持ち替え）の全コマで、腕（上腕・前腕・手袋）と運転席の固定物（STEER_HR の下に無いメッシュ:
    計器盤・風防・ケージ・内張り・座席・ベルト・シフト・コラム…）のすき間が 10 mm 以上（tools/driver_clearance.py）。
    離れている手の手袋・前腕と回るハンドル（リム・スポーク・ボス）は、浮き sin(πu) が 0.7 以上のコマで 10 mm 以上。"""
    import cockpit_points
    import driver
    import driver_clearance as dc
    import driver_pose as dp
    import driver_steer as ds
    tracks = ksanim.read(built / "animations" / "steer.ksanim")
    kd = built.parent / "driver" / (driver.DRIVER_NAME + ".kn5")
    C = cockpit_points.driver_cockpit()
    rest, eye_local, toe = dp.load_driver(kd)
    seated = dp.solve_seated(rest, C, eye_local, toe=toe)
    plan = ds.regrip_plan(ds.grip_arcs(seated, C), driver.STEER_ANIM_LOCK_DEG, driver.GRIP_DOWN_DEG, cockpit_points.STEER_SPOKE_CLOCK_DEG)
    lift = {a: [] for a in "LR"}
    for i in range(driver.FRAMES):
        th = ds.frame_angle(i, driver.STEER_ANIM_LOCK_DEG, driver.FRAMES)
        for a in "LR":
            u = ds.hand_state(plan, a, th)[1]
            lift[a].append(0.0 if u is None else float(np.sin(np.pi * u)))
    high = {a: [x >= 0.7 for x in lift[a]] for a in "LR"}
    rows = dc.measure(tracks, dc.Skin(kd), C, driver.STEER_ANIM_LOCK_DEG, car_kn5=built / (paths.CAR_NAME + ".kn5"), free=high)
    worst = {}
    for r in rows:
        for k, v in r.items():
            if isinstance(k, tuple) and k[0] in ("運転席", "ハンドル") and v[0] < worst.get(k, (np.inf,))[0]:
                worst[k] = (v[0], r["theta"], v[1])
    print({"%s%s" % k: "%.1f mm（%+.0f°、%s）" % (1000 * v[0], v[1], v[2]) for k, v in worst.items()})
    for a in "LR":
        assert worst[("運転席", a)][0] >= 0.010, (a, worst[("運転席", a)])
        assert worst[("ハンドル", a)][0] >= 0.010, (a, worst[("ハンドル", a)])


def test_driver_hip_node_matches_cockpit_points(built):
    """運転席の作者の空 DRIVER_HIP（03c から。04b の案 A でも RIG_Center を置く位置）は cockpit_points.DRIVER_HIP と同じ（直すのは cockpit_points の 1 行）。"""
    import cockpit_points
    idx = validate._index(read(built, paths.CAR_NAME + ".kn5").root)
    if "DRIVER_HIP" not in idx:
        pytest.skip("運転席に DRIVER_HIP の空がまだ無い（依頼 03c 待ち）")
    assert np.allclose(idx["DRIVER_HIP"][2][:3, 3], cockpit_points.DRIVER_HIP, atol=1e-4)


def test_needle_rest_angles(built):
    """針のメッシュの先端は、ARROW_* のローカル XY 面で、文字盤の 12 時（世界の上を面に写した向き）から作者の report.md の静止の角度
    （運転手から見て時計回り +）: 回転計 −132°（0 r/min）、水温・油圧 −90°（40 °C・0 kPa）、燃料 −67.5°（⅛）。ローカル Z は運転手から
    遠ざかるので、Z まわりの右回りの +角度 が運転手から見て時計回り。analog_instruments.ini の ZERO・STEP はこの静止の角度を前提にしている。"""
    idx = validate._index(read(built, paths.CAR_NAME + ".kn5").root)
    for arrow, want in (("ARROW_RPM", -132.0), ("ARROW_TEMP", -90.0), ("ARROW_OIL", -90.0), ("ARROW_FUEL", -67.5)):
        needle = [c for c in idx[arrow][0].children if c.name.endswith("vermilion needle")]
        assert len(needle) == 1, arrow
        v = np.frombuffer(needle[0].vertices, "<f4").reshape(-1, 11)[:, :3].astype("f8")
        tip = v[np.argmax(np.hypot(v[:, 0], v[:, 1]))]
        up = idx[arrow][2][:3, :3].T @ np.array([0.0, 1.0, 0.0])
        ang = np.degrees(np.arctan2(up[0] * tip[1] - up[1] * tip[0], up[0] * tip[0] + up[1] * tip[1]))
        assert ang == pytest.approx(want, abs=1.0), (arrow, ang)
