import subprocess
from pathlib import Path

import numpy as np
import pytest

import hardpoints
import kn5io
import paths
import spec
import textures

ROOT = Path(__file__).resolve().parent.parent
pytestmark = pytest.mark.skipif(not (paths.BLENDER and Path(paths.BLENDER).exists()),
                                reason="Blender not found")
WHEELS = ("LF", "RF", "LR", "RR")


def blender(*args):
    return subprocess.run([paths.BLENDER, "-b", *args], capture_output=True, text=True)


def build(script, name, tmp):
    out = tmp / (name + ".blend")
    r = blender("--python", str(ROOT / "blender" / script), "--", "--out", str(out))
    assert out.exists(), r.stdout + r.stderr
    return out


def export(blend, tex, out):
    r = blender(str(blend), "--python", str(ROOT / "tools/blend_to_kn5.py"), "--",
                "--materials", str(ROOT / "tools/materials.json"),
                "--tex-dir", str(tex), "--out", str(out))
    assert r.returncode == 0, r.stdout + r.stderr
    return kn5io.read(out)


@pytest.fixture(scope="module")
def kn5s(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("m1")
    tex = tmp / "tex"; textures.make_default_textures(tex)
    return (export(build("m1_box_buggy.py", "box", tmp), tex, tmp / "box.kn5"),
            export(build("m1_collider.py", "col", tmp), tex, tmp / "col.kn5"))


def mat(n):
    """kn5 のダミーの行列（行優先 4x4 の転置で保存）。"""
    return np.array(n.matrix).reshape(4, 4).T if n.cls == 1 and n.matrix is not None else np.eye(4)


def index(root):
    """name -> (node, parent, world 4x4)。"""
    out = {}

    def rec(n, parent, M):
        M = M @ mat(n)
        out[n.name] = (n, parent, M)
        for c in n.children:
            rec(c, n, M)
    rec(root, None, np.eye(4))
    return out


def kn5_pos(p):   # Blender(bx,by,bz) -> kn5(-bx, bz, by)
    return np.array([-p[0], p[2], p[1]])


def wpos(idx, name):
    return idx[name][2][:3, 3]


def verts(node):
    return np.frombuffer(node.vertices, "<f4").reshape(-1, 11)[:, :3]


def test_wheels_at_axles(kn5s):
    idx = index(kn5s[0].root)
    s = spec.load()
    for w in WHEELS:
        expect = kn5_pos(hardpoints.wheel_centre(s, w))
        assert wpos(idx, "WHEEL_" + w) == pytest.approx(expect, abs=1e-3)
        assert wpos(idx, "SUSP_" + w) == pytest.approx(expect, abs=1e-3)


def test_all_dir_nodes_exported(kn5s):
    names = [n.name for n in kn5io.walk(kn5s[0].root) if n.name.startswith("DIR_")]
    assert len(names) == 32 and len(set(names)) == 32
    for w in WHEELS:
        want = {"PROBE_PX", "PROBE_NX", "ARM_UP", "ARM_LO", "DAMPER_TOP", "DAMPER_ROD", "SHAFT",
                "TIEROD" if w[1] == "F" else "TOELINK"}
        assert {n[4:-3] for n in names if n.endswith("_" + w)} == want, w


def test_dir_targets_at_hardpoints(kn5s):
    idx = index(kn5s[0].root)
    t = hardpoints.table(spec.load())
    for w in WHEELS:
        h = t[w]
        pairs = {"ARM_LO": h["ARM_LO_OUT"], "ARM_UP": h["ARM_UP_OUT"], "PROBE_PX": h["ARM_LO_OUT"],
                 "PROBE_NX": h["ARM_LO_OUT"], "DAMPER_TOP": h["DAMPER_BOT"], "DAMPER_ROD": h["DAMPER_TOP"],
                 "SHAFT": h["SHAFT_OUT"], ("TIEROD" if w[1] == "F" else "TOELINK"): h["TIEROD_IN"]}
        for k, p in pairs.items():
            assert wpos(idx, f"DIR_{k}_{w}") == pytest.approx(kn5_pos(p), abs=1e-3), (k, w)
        # 向けられる側の原点
        origins = {"ARM_LO": tuple((np.array(h["ARM_LO_IN_F"]) + h["ARM_LO_IN_R"]) / 2),
                   "ARM_UP": tuple((np.array(h["ARM_UP_IN_F"]) + h["ARM_UP_IN_R"]) / 2),
                   "PROBE_PX": tuple((np.array(h["ARM_LO_IN_F"]) + h["ARM_LO_IN_R"]) / 2),
                   "PROBE_NX": tuple((np.array(h["ARM_LO_IN_F"]) + h["ARM_LO_IN_R"]) / 2),
                   "DAMPER_TOP": h["DAMPER_TOP"], "DAMPER_ROD": h["DAMPER_BOT"], "SHAFT": h["SHAFT_IN"],
                   ("TIEROD" if w[1] == "F" else "TOELINK"): h["TIEROD_OUT"]}
        for k, p in origins.items():
            assert wpos(idx, f"{k}_{w}") == pytest.approx(kn5_pos(p), abs=1e-3), (k, w)


def test_chain_left_only(kn5s):
    idx = index(kn5s[0].root)
    for w in WHEELS:
        want = ("ARM_LO_" if w[0] == "L" else "SUSP_") + w
        for n in ("DIR_DAMPER_TOP_", "DAMPER_ROD_"):
            assert idx[n + w][1].name == want, (n, w)


def test_dir_parents(kn5s):
    idx = index(kn5s[0].root)
    root = kn5s[0].root
    for w in WHEELS:
        for k in ("ARM_UP", "ARM_LO", "SHAFT", "PROBE_PX", "PROBE_NX"):
            assert idx[f"DIR_{k}_{w}"][1].name == "SUSP_" + w
        link = "TIEROD" if w[1] == "F" else "TOELINK"
        assert idx[f"DIR_{link}_{w}"][1] is root
        assert idx[f"DIR_DAMPER_ROD_{w}"][1] is root
        assert idx[f"SPRING_{w}"][1].name == "DAMPER_TOP_" + w
        for k in ("ARM_UP", "ARM_LO", "SHAFT", "DAMPER_TOP", "PROBE_PX", "PROBE_NX"):
            assert idx[f"{k}_{w}"][1] is root, (k, w)


def test_no_mesh_children(kn5s):
    for k in kn5s:
        for n in kn5io.walk(k.root):
            if n.cls == 2:
                assert not n.children, n.name


def test_top_level_wheels(kn5s):
    idx = index(kn5s[0].root)
    for w in WHEELS:
        for n in ("WHEEL_", "SUSP_"):
            assert idx[n + w][1] is kn5s[0].root


def test_stick_axes_in_kn5(kn5s):
    """試走 1 本目（2026-11-29）: AC はダミーの kn5 ローカル +X を DIR_ へ向ける（4 輪とも、左右同じ）。
    本命の部品は、静止時にすでに kn5 ローカル +X が DIR_ を向き、棒も +X 側に伸びる（Blender の −X）。
    試験棒は 1 本目と同じ: ダミーの kn5 ローカル −X が DIR_ を向き、PX（赤）は −X 側、NX（青）は +X 側に伸びる。ばねは kn5 の Y に沿う。"""
    idx = index(kn5s[0].root)

    def unit(v):
        return v / np.linalg.norm(v)

    for w in WHEELS:
        arm = np.linalg.norm(wpos(idx, f"DIR_ARM_LO_{w}") - wpos(idx, f"ARM_LO_{w}"))
        px = verts(idx[f"PROBE_PX_{w}_GEO"][0]); nx = verts(idx[f"PROBE_NX_{w}_GEO"][0])
        want = arm + 0.08                       # 腕より 0.08 m 以上長く、先が球関節の外へ出る
        assert px[:, 0].min() == pytest.approx(-want, abs=1e-3) and px[:, 0].max() < 0.03
        assert nx[:, 0].max() == pytest.approx(want, abs=1e-3) and nx[:, 0].min() > -0.03
        for tag in ("PX", "NX"):                # 試験棒のダミーは kn5 −X が DIR_ を向く（1 本目と同じ）
            n = idx[f"PROBE_{tag}_{w}"][2]
            d = wpos(idx, f"DIR_PROBE_{tag}_{w}") - n[:3, 3]
            assert np.dot(unit(-n[:3, 0]), unit(d)) == pytest.approx(1.0, abs=1e-3), (tag, w)
        arm_g = verts(idx[f"ARM_LO_{w}_GEO"][0])
        assert (px[:, 1:].max() - px[:, 1:].min()) > (arm_g[:, 1:].max() - arm_g[:, 1:].min()) + 0.01   # 腕より太い
        sp = verts(idx[f"SPRING_{w}_GEO"][0])
        ext = sp.max(0) - sp.min(0)
        assert ext[1] > 3 * ext[0] and ext[1] > 3 * ext[2]
        assert len(sp) <= 65535
        # ばねのローカル Y（kn5）の世界向きは、上の取付から下の取付への向き
        a = idx[f"SPRING_{w}"][2][:3, 1]
        d = wpos(idx, f"DIR_DAMPER_TOP_{w}") - wpos(idx, f"DAMPER_TOP_{w}")
        assert np.dot(unit(a), unit(d)) == pytest.approx(1.0, abs=1e-3)
        # 親（DAMPER_TOP）のローカルで見ても、ばねの Y は親の kn5 +X（AC が DIR_ へ向ける軸）、原点は親の原点。
        # ゲームで DAMPER_TOP が下の取付へ向け直されても、ばねはダンパーの軸に沿ったまま
        loc = mat(idx[f"SPRING_{w}"][0])
        assert unit(loc[:3, 1]) == pytest.approx([1.0, 0.0, 0.0], abs=1e-3), w
        assert loc[:3, 3] == pytest.approx([0.0, 0.0, 0.0], abs=1e-4), w
        # 本命の部品: ダミーの kn5 +X が DIR_ を向き、棒の先（kn5 ローカル +X 端）がその向きに伸び、−X 側へははみ出さない
        link = "TIEROD" if w[1] == "F" else "TOELINK"
        for name in ("ARM_UP", "ARM_LO", "DAMPER_TOP", "DAMPER_ROD", "SHAFT", link):
            n = idx[f"{name}_{w}"][2]
            d = wpos(idx, f"DIR_{name}_{w}") - n[:3, 3]
            assert np.dot(unit(n[:3, 0]), unit(d)) == pytest.approx(1.0, abs=1e-3), (name, w)
            g = verts(idx[f"{name}_{w}_GEO"][0])
            tip = n[:3, :3] @ np.array([g[:, 0].max(), 0, 0])
            assert g[:, 0].max() > 0.1, (name, w)
            assert np.dot(unit(tip), unit(d)) == pytest.approx(1.0, abs=1e-3), (name, w)
            assert g[:, 0].min() > -0.03, (name, w)   # 反対側へはみ出さない
        # kn5 の Y（上）はおおむね上向き（AC の向け直しは Y を上に保つとされる。静止の姿勢と近いほど、向け直しでの回りが小さい）
        for name in ("ARM_UP", "ARM_LO", "SHAFT", link):
            assert idx[f"{name}_{w}"][2][1, 1] > 0.5, (name, w)


def test_damper_halves_overlap_over_travel(kn5s):
    """上下端（バンプ・リバウンド）でも、ダンパーの 2 本の重なりが 0 より大きい。"""
    idx = index(kn5s[0].root)
    s = spec.load()
    for w in WHEELS:
        lt = verts(idx[f"DAMPER_TOP_{w}_GEO"][0])[:, 0].max()      # 棒は kn5 ローカル +X 側
        lr = verts(idx[f"DAMPER_ROD_{w}_GEO"][0])[:, 0].max()
        bump, rest, droop = hardpoints.damper_lengths(s, w)
        assert bump < rest < droop
        for L in (bump, rest, droop):
            assert lt + lr - L > 0.0, (w, L)


def test_body_box(kn5s):
    idx = index(kn5s[0].root)
    v = verts(idx["BODY"][0]) + idx["BODY"][2][:3, 3]
    lo, hi = v.min(0), v.max(0)
    s = spec.load()
    # kn5: x 幅, y 高さ, z 長さ（幅は足まわりより内側の 0.26）。長さと床の高さは spec（倍率を掛けた値）、
    # 幅・高さ・翼端板の高さ 1.40 は blender/m1_box_buggy.py の直書き（倍率を掛けていない。M1 の箱は回帰の確認用）
    assert hi - lo == pytest.approx([0.26, 0.60, s["length"]], abs=1e-3)
    assert lo[1] == pytest.approx(s["ground_clearance"], abs=1e-3)
    p = idx["ENDPLATE"]
    pv = verts(p[0]) + p[2][:3, 3]
    assert pv[:, 1].max() == pytest.approx(1.40, abs=1e-3) and pv[:, 2].mean() < 0


def test_body_inside_suspension(kn5s):
    """車体の箱と後ろの目印の板は、足まわりのどの取付点よりも 0.01 m 以上内側（試走の写真で足まわりを隠さない）。"""
    idx = index(kn5s[0].root)
    s = spec.load()
    hp_min = min(abs(p[0]) for w in WHEELS for p in hardpoints.table(s)[w].values())
    for name in ("BODY", "ENDPLATE"):
        v = verts(idx[name][0]) + idx[name][2][:3, 3]
        x = float(np.abs(v[:, 0]).max())
        assert x <= 0.13 + 1e-6 and x <= hp_min - 0.01, (name, x, hp_min)


def test_collider_box(kn5s):
    col = kn5s[1]
    meshes = [n for n in kn5io.walk(col.root) if n.cls == 2]
    assert [m.name for m in meshes] == ["COLLIDER_BODY"] and len(meshes[0].indices) == 36
