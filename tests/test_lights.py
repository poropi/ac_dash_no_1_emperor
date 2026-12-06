"""灯火（tools/lights.py）: data/lights.ini と extension/ext_config.ini の灯火の節の中身と、kn5 との突き合わせ（lights.problems）。
Blender の要らない作り物の kn5 で確かめる。組み立てた外装の kn5 との突き合わせは test_exterior_export.py の test_lights_point_at_kn5。"""
import struct

import numpy as np

import csp
import kn5io
import lights
import validate


def _sections(text):
    return lights._sections(text)


def _mesh(name, matid, lo, hi):
    """lo〜hi の箱の 8 頂点のメッシュ（頂点は位置・法線・UV・接線の 11 float）。"""
    pts = [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    v = b"".join(struct.pack("<11f", *p, 0, 0, 1, 0, 0, 1, 0, 0) for p in pts)
    return kn5io.Node(2, name, 1, vertices=v, indices=[0, 1, 2], matid=matid)


# 外装の kn5 の実測（build の dash_emperor.kn5、2026-11-29）に近い箱
BOXES = {
    "LIGHT_HEAD_L": ((0.454, 0.939, 1.091), (0.495, 0.981, 1.122)),
    "LIGHT_HEAD_R": ((-0.495, 0.939, 1.091), (-0.454, 0.981, 1.122)),
    "Headlamp optical glass L": ((0.36, 0.849, 1.135), (0.589, 1.077, 1.161)),
    "Headlamp optical glass R": ((-0.589, 0.849, 1.135), (-0.36, 1.077, 1.161)),
    "LIGHT_TAIL_L": ((0.38, 0.906, -1.488), (0.432, 0.956, -1.483)),
    "LIGHT_TAIL_R": ((-0.432, 0.906, -1.488), (-0.38, 0.956, -1.483)),
    "LIGHT_BRAKE_L": ((0.434, 0.906, -1.488), (0.476, 0.956, -1.483)),
    "LIGHT_BRAKE_R": ((-0.476, 0.906, -1.488), (-0.434, 0.956, -1.483)),
    "LIGHT_REVERSE_L": ((0.481, 0.906, -1.488), (0.499, 0.956, -1.483)),
    "LIGHT_REVERSE_R": ((-0.499, 0.906, -1.488), (-0.481, 0.956, -1.483)),
}
# 計器の文字盤と針（位置は突き合わせに使わないので適当な箱）
for _i, _n in enumerate(lights.GAUGE_NODES):
    BOXES[_n] = ((0.1 * _i, 0.7, -0.3), (0.1 * _i + 0.05, 0.75, -0.29))
# 依頼 04e の後ろのレンズ（発光体の 4 mm 後ろ）
for _n in lights.LENSES:
    _lo, _hi = BOXES["LIGHT_" + _n.split()[-1]]
    BOXES[_n] = ((_lo[0], _lo[1], -1.492), (_hi[0], _hi[1], -1.489))
MATS = ("light_emit", "glass_light", "paint", "interior_gauge_face", "interior_gauge_pointer", "glass_light_red")


def fake_kn5(skip=(), material=None):
    """灯火 8 つ（light_emit）とヘッドライトのレンズ 2 つ（glass_light）の kn5。skip の名前は入れない。
    material={名前: 材質の番号} で材質を替える（MATS の番号: 0 light_emit、1 glass_light、2 paint、3 文字盤、4 針、5 赤いレンズ）。"""
    material = material or {}
    mats = [kn5io.Mat(n, "ksPerPixel", 0, 0, 0) for n in MATS]
    root = kn5io.Node(1, "dash_emperor", 1, matrix=tuple(np.eye(4).ravel()))
    for n, (lo, hi) in BOXES.items():
        if n not in skip:
            m = 1 if n.startswith("Headlamp") else MATS.index(lights.MATERIAL[n])
            root.children.append(_mesh(n, material.get(n, m), lo, hi))
    return kn5io.Kn5(6, 0, [], mats, root)


def ext_text(k):
    vs = lights._world_vertices(k)
    pos = {n: tuple(vs[n].mean(0)) for n in lights.ALL_NODES if n in vs}
    head = {n: (float(vs[n].mean(0)[0]), float(vs[n].mean(0)[1]), float(vs[lights.HEAD_GLASS[n]][:, 2].max() + 0.02))
            for n in lights.HEAD}
    return lights.ext_config(pos, head)


def test_lights_ini_sections():
    """AC の lights.ini: VERSION=3、ヘッドライトと尾灯は [LIGHT_n]（ライト点灯で光る）、制動灯は [BRAKE_n]（踏むと光る、
    消灯時の色は 0 = 尾灯と別の箱なので点灯中も踏まなければ消える）。後退灯は AC 本体に無いので CSP 側。"""
    sec = _sections(lights.lights_ini())
    assert sec["HEADER"] == {"VERSION": "3"}
    assert [sec["LIGHT_%d" % i]["NAME"] for i in range(14)] == lights.HEAD + lights.TAIL + lights.TAIL_LENS + lights.GAUGE_NODES
    assert "LIGHT_14" not in sec
    assert [sec["BRAKE_%d" % i]["NAME"] for i in range(4)] == lights.BRAKE + lights.BRAKE_LENS
    assert "BRAKE_4" not in sec
    assert all(sec["BRAKE_%d" % i]["OFF_COLOR"] == "0,0,0" for i in range(4))
    r, g, b = (float(x) for x in sec["BRAKE_0"]["COLOR"].split(","))
    assert r > 10 * max(g, b)                       # 制動灯は赤
    assert not any(n in lights.lights_ini() for n in lights.REVERSE)


def test_ext_config_light_sections():
    """CSP: ヘッドライトの光源 2 つ（前向き・少し下向き・路面を照らす）、発光は HEAD・TAIL がライト、BRAKE がブレーキ、REVERSE がリバース。"""
    sec = _sections(ext_text(fake_kn5()))
    assert sec["BASIC"]["HEADLIGHTS_ARE_HEADLIGHTS"] == "1"
    for i in range(2):
        h = sec["LIGHT_HEADLIGHT_%d" % i]
        d = [float(x) for x in h["DIRECTION"].split(",")]
        assert d[2] > 0.9 and -0.2 < d[1] < 0 and d[0] == 0
        assert h["AFFECTS_TRACK"] == "1"
    names = lambda s: [n.strip() for n in sec[s]["NAME"].split(",")]
    assert names("EMISSIVE_LIGHT_0") == lights.HEAD
    assert names("EMISSIVE_LIGHT_1") == lights.TAIL
    assert names("EMISSIVE_BRAKE_0") == lights.BRAKE
    assert names("EMISSIVE_REVERSE_0") == lights.REVERSE
    assert "FALLBACK_HEADLIGHTS_COLOR" not in sec["EMISSIVE_BRAKE_0"]     # 点灯中は尾灯が光る。制動灯は踏んだときだけ


def test_ext_config_box_has_no_lights():
    """M1 の箱（灯火なし）の ext_config には灯火の節が無い。外装は末尾に足す。"""
    plain = csp.ext_config()
    assert "EMISSIVE_" not in plain and "LIGHT_HEADLIGHT" not in plain and "[BASIC]" not in plain
    lit = csp.ext_config(lights_text=ext_text(fake_kn5()))
    assert lit.startswith(plain) and "[EMISSIVE_BRAKE_0]" in lit


def test_problems_clean():
    k = fake_kn5()
    assert lights.problems(lights.lights_ini(), ext_text(k), k) == []


def test_problems_missing_mesh():
    """kn5 に無いメッシュを指していたら言う。"""
    good = fake_kn5()
    t = ext_text(good)
    k = fake_kn5(skip=("LIGHT_BRAKE_L",))
    bad = lights.problems(lights.lights_ini(), t, k)
    assert any("lights.ini の [BRAKE_0] の LIGHT_BRAKE_L が kn5 のメッシュに無い" in p for p in bad)
    assert any("ext_config.ini の [EMISSIVE_BRAKE_0] の LIGHT_BRAKE_L が kn5 のメッシュに無い" in p for p in bad)


def test_problems_wrong_material():
    """指したメッシュの材質が light_emit でなければ言う。"""
    k = fake_kn5(material={"LIGHT_TAIL_R": 2})
    bad = lights.problems(lights.lights_ini(), ext_text(k), k)
    assert any("LIGHT_TAIL_R の材質が paint" in p for p in bad)


def test_problems_light_left_out():
    """作った灯火（ALL_NODES）がどの節にも無ければ言う。"""
    k = fake_kn5()
    t = ext_text(k).replace("NAME=LIGHT_REVERSE_L, LIGHT_REVERSE_R", "NAME=LIGHT_REVERSE_L")
    assert lights.problems(lights.lights_ini(), t, k) == ["灯火 LIGHT_REVERSE_R がどの節にも無い"]


def test_problems_headlight_behind_lens():
    """ヘッドライトの光源がレンズの前面より後ろ（バスの「中心 +0.05」だと z 1.158 でレンズの中）なら言う。"""
    k = fake_kn5()
    vs = lights._world_vertices(k)
    pos = {n: tuple(vs[n].mean(0)) for n in lights.ALL_NODES}
    head = {n: (pos[n][0], pos[n][1], pos[n][2] + 0.05) for n in lights.HEAD}
    bad = lights.problems(lights.lights_ini(), lights.ext_config(pos, head), k)
    assert len(bad) == 2 and all("前面より後ろ" in p for p in bad)


def test_validate_reads_build_files(tmp_path):
    """validate.light_problems は build の data/lights.ini と extension/ext_config.ini を読む。"""
    k = fake_kn5()
    (tmp_path / "data").mkdir()
    (tmp_path / "extension").mkdir()
    (tmp_path / "data" / "lights.ini").write_text(lights.lights_ini(), encoding="utf8")
    (tmp_path / "extension" / "ext_config.ini").write_text(csp.ext_config(lights_text=ext_text(k)), encoding="utf8")
    assert validate.light_problems(tmp_path, k) == []
    assert validate.light_problems(tmp_path, fake_kn5(skip=("LIGHT_HEAD_R",))) != []


def test_gauges_light_with_headlights():
    """計器 4 つ（回転計・油圧・水温・燃料）の文字盤と針が、ヘッドライトと同じ系統（AC の [LIGHT_n]、CSP の EMISSIVE_LIGHT_n）で光る。
    色は暖かい白（R ≥ G ≥ B）で、ヘッドライトの発光体（10,10,13）よりずっと弱い（まぶしくしない）。消灯時は 0。"""
    assert len(lights.GAUGE_NODES) == 8
    ac = {v["NAME"]: v for k, v in _sections(lights.lights_ini()).items() if k.startswith("LIGHT_")}
    ext = {v["NAME"]: v for k, v in _sections(ext_text(fake_kn5())).items() if k.startswith("EMISSIVE_LIGHT_")}
    for n in lights.GAUGE_NODES:
        r, g, b = (float(x) for x in ac[n]["COLOR"].split(","))
        assert r >= g >= b > 0 and r <= 2.0, (n, r, g, b)
        assert ext[n]["OFF_COLOR"] == "0,0,0" and ext[n]["COLOR"].split(", ")[0] == ac[n]["COLOR"]   # CSP は同じ色に倍率 1


def test_problems_gauge_wrong_material():
    """計器の照明が、文字盤・針の材質でないメッシュを指していたら言う（同名で材質が替わったときに気づく）。"""
    k = fake_kn5(material={"Rpm printed scale": 2})
    bad = lights.problems(lights.lights_ini(), ext_text(k), k)
    assert any("Rpm printed scale の材質が paint（interior_gauge_face でない）" in p for p in bad)
    k = fake_kn5(skip=("Fuel vermilion needle",))
    assert any("Fuel vermilion needle が kn5 のメッシュに無い" in p for p in lights.problems(lights.lights_ini(), ext_text(k), k))


def test_brake_light_source_short_and_dim():
    """制動灯が路面を照らす光源 [LIGHT_BRAKE_0] を書いて、CSP の推測（RANGE 5 m を内部で調整・SPOT 約 175°・色は発光から）を
    上書きする。後ろ 2〜3 m の路面がうっすら赤い程度: RAW_RANGE=1 で RANGE 3 m 以下、後ろ向きで少し下向き、色は赤で倍率 1 以下。
    POSITION・MIRROR は書かない（メッシュから推測のまま、依頼 04e で灯火が動いても追従）。制動灯そのものの発光は前のまま。"""
    sec = _sections(ext_text(fake_kn5()))
    b = sec["LIGHT_BRAKE_0"]
    assert b["RAW_RANGE"] == "1" and float(b["RANGE"]) <= 3.0 and b["RANGE_GRADIENT_OFFSET"] == "0"
    d = [float(x) for x in b["DIRECTION"].split(",")]
    assert d[2] < -0.9 and -0.2 < d[1] < 0 and d[0] == 0
    assert float(b["SPOT"]) < 175
    r, g, bl, m = (float(x) for x in b["COLOR"].split(","))
    assert r > 10 * max(g, bl) and m <= 1
    assert "POSITION" not in b and "MIRROR" not in b
    assert "LIGHT_BRAKES" not in sec and "LIGHT_BRAKE_1" not in sec
    # 制動灯そのものの明るさは変えない（b85da11 の値）
    assert sec["EMISSIVE_BRAKE_0"]["COLOR"] == "115,2,1, 1.5"
    assert all(v["COLOR"] == "120,6,3" for k, v in _sections(lights.lights_ini()).items() if k.startswith("BRAKE_"))
    assert sec["LIGHTING"]["EMISSIVE_MULT"] == "3"


def test_lenses_light_with_their_section():
    """依頼 04e の後ろのレンズ 6 個: 尾灯のレンズはライト点灯（AC [LIGHT_n]・CSP EMISSIVE_LIGHT）、制動灯のレンズは踏むと（[BRAKE_n]・
    EMISSIVE_BRAKE）、後退灯のレンズはリバースで白く（EMISSIVE_REVERSE）。色は同じ区画の発光体と同じ。レンズの節は路面を照らす
    光源を作らせない（CAST_LIGHT=0）。尾灯の発光体も CAST_LIGHT=0、後退灯の発光体は 1 のまま。"""
    ac = {v["NAME"]: (k, v) for k, v in _sections(lights.lights_ini()).items() if "NAME" in v}
    sec = _sections(ext_text(fake_kn5()))
    csp = {v["NAME"]: (k, v) for k, v in sec.items() if k.startswith("EMISSIVE_")}
    for lens, kind in [(n, "LIGHT") for n in lights.TAIL_LENS] + [(n, "BRAKE") for n in lights.BRAKE_LENS] + \
                      [(n, "REVERSE") for n in lights.REVERSE_LENS]:
        k, v = csp[lens]
        assert k.startswith("EMISSIVE_%s_" % kind) and v["CAST_LIGHT"] == "0" and v["OFF_COLOR"] == "0,0,0", lens
        emitter = "LIGHT_" + lens.split()[-1]
        same = [x for x in csp.values() if emitter in [n.strip() for n in x[1]["NAME"].split(",")]][0]
        assert same[0].startswith("EMISSIVE_%s_" % kind) and v["COLOR"] == same[1]["COLOR"], lens
        if kind == "REVERSE":
            assert lens not in ac                                   # AC 本体に後退灯は無い
            r, g, b, _ = (float(x) for x in v["COLOR"].split(","))
            assert min(r, g, b) > 0.5 * max(r, g, b)                # 白（透明のレンズ）
        else:
            assert ac[lens][0].startswith("LIGHT_" if kind == "LIGHT" else "BRAKE_")
            assert ac[lens][1]["COLOR"] == ac[emitter][1]["COLOR"]
    assert sec["EMISSIVE_LIGHT_1"]["CAST_LIGHT"] == "0" and sec["EMISSIVE_REVERSE_0"]["CAST_LIGHT"] == "1"
    assert len({k for k in sec if k.startswith("EMISSIVE_")}) == 2 + 2 + 3 + 3 + len(lights.GAUGE_NODES)


def test_problems_lens_wrong_material():
    """レンズが決まった材質（尾灯・制動灯 glass_light_red、後退灯 glass_light）でなければ言う。"""
    k = fake_kn5(material={"Tail light flutes BRAKE_L": 1})
    bad = lights.problems(lights.lights_ini(), ext_text(k), k)
    assert any("Tail light flutes BRAKE_L の材質が glass_light（glass_light_red でない）" in p for p in bad)
    k = fake_kn5(skip=("Tail light flutes REVERSE_R",))
    assert any("Tail light flutes REVERSE_R が kn5 のメッシュに無い" in p for p in lights.problems(lights.lights_ini(), ext_text(k), k))


def test_04e_materials_match_the_designer_reference():
    """依頼 04e で増えた材質 glass_light_red・glass_head_reflector を tools/materials.json に持ち、定義はデザイン担当の参考
    （design/exterior/kn5_materials/materials.json）と同じ。単色の DDS（tools/textures.py）は参考の DDS とバイト単位で同じ。"""
    import json
    from pathlib import Path
    import textures
    root = Path(__file__).resolve().parents[1]
    ours = json.loads((root / "tools" / "materials.json").read_text())
    ref = json.loads((root / "design" / "exterior" / "kn5_materials" / "materials.json").read_text())
    for m in ("glass_light_red", "glass_head_reflector"):
        assert ours[m] == ref[m]
        dds = ours[m]["tex"][0][2]
        assert textures.dds_bytes(*textures.DEFAULTS[dds]) == (root / "design" / "exterior" / "kn5_materials" / dds).read_bytes()
