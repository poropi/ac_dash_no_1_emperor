"""Blender なしで走る validate の単体テスト。最小の車フォルダを tmp に作る。"""
from pathlib import Path

import pytest

import hardpoints
import kn5io
import paths
import validate

IDENT = (1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1)


def kn5(levels):
    mesh = kn5io.Node(2, "COLLIDER_BODY", 1)
    mesh.vertices = b"\0" * 44
    mesh.indices = [0, 0, 0]
    inner = mesh
    for _ in range(levels - 2):
        inner = kn5io.Node(1, "COLLIDER_BODY", 1, children=[inner], matrix=IDENT)
    root = kn5io.Node(1, paths.CAR_NAME, 1, children=[inner], matrix=IDENT)
    return kn5io.Kn5(5, None, [], [], root)


def make_car(tmp, levels=3, skip=()):
    car = Path(tmp) / paths.CAR_NAME
    files = list(validate.FIXED) + ["data/" + n for n in validate.data_files()]
    for f in files + ["skins/0/ui_skin.json", "skins/0/livery.png", "skins/0/preview.jpg"]:
        if f in skip:
            continue
        p = car / f
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(b"{}" if f == "ui/ui_car.json" else b"x")
    for name in (validate.MAIN, "collider.kn5"):
        if name not in skip:
            kn5io.write(kn5(3 if name == validate.MAIN else levels), car / name)
    return car


def test_minimal_car_ok(tmp_path):
    bad = validate.validate(make_car(tmp_path))
    # 主 kn5 に NODES が無いので、その分だけ指摘される。collider とファイル欠落は無い
    assert not [b for b in bad if "collider" in b or b.startswith("無い")], bad
    assert any("WHEEL_LF" in b for b in bad)


def test_missing_required_flagged(tmp_path):
    for f in ("data/car.ini", "sfx/GUIDs.txt", "extension/ext_config.ini", "animations/spring_LF.ksanim"):
        bad = validate.validate(make_car(tmp_path / f.replace("/", "_"), skip=(f,)))
        assert any(f in b for b in bad), (f, bad)


def test_two_level_collider_flagged(tmp_path):
    bad = validate.validate(make_car(tmp_path, levels=2))
    assert any("collider" in b and "dummy" in b for b in bad), bad


def test_three_level_collider_not_flagged(tmp_path):
    assert not any("collider" in b for b in validate.validate(make_car(tmp_path, levels=3)))


def test_no_skin_flagged(tmp_path):
    car = make_car(tmp_path)
    import shutil
    shutil.rmtree(car / "skins")
    assert any("skins" in b for b in validate.validate(car))


def test_absent_files_reported_as_warnings_not_problems(tmp_path):
    warns = []
    bad = validate.validate(make_car(tmp_path), warns)
    absent = [w for w in warns if "照合" not in w]       # refs/borrowed が無い所では、照合していない旨の WARN も出る
    assert len(absent) == 1 and "throttle.lut" in absent[0] and "driver" not in absent[0]
    assert validate.M1_ABSENT <= set(validate.COMMON_ALL)


def test_mesh_with_children_is_flagged():
    child = kn5io.Node(1, "HINGE", 1, matrix=IDENT)
    mesh = kn5io.Node(2, "DOOR_FRONT", 1, children=[child])
    mesh.vertices = b"\0" * 44
    mesh.indices = [0, 0, 0]
    root = kn5io.Node(1, paths.CAR_NAME, 1, children=[mesh], matrix=IDENT)
    bad = validate.mesh_children_problems(root)
    assert len(bad) == 1 and "DOOR_FRONT" in bad[0]
    dummy = kn5io.Node(1, "DOOR_FRONT", 1, children=[kn5io.Node(2, "DOOR_FRONT_GEO", 1), child], matrix=IDENT)
    assert validate.mesh_children_problems(kn5io.Node(1, paths.CAR_NAME, 1, children=[dummy], matrix=IDENT)) == []


def test_spring_ksanim_checked(tmp_path):
    """ばねの ksanim の中身（2 コマ、Y が 伸び/縮み）が違えば指摘する。"""
    import ksanim
    car = make_car(tmp_path)
    f = Path(car) / "animations" / "spring_LF.ksanim"
    ksanim.write({"SPRING_LF": [ksanim.Frame((0, 0, 0, 1), (0, 0, 0), (1, 1, 1))]}, f)
    assert any("spring_LF.ksanim" in b for b in validate.validate(car))


@pytest.mark.parametrize("f", validate.DRIVER_FILES)
def test_driver_files_required(tmp_path, f):
    """運転手の 3 点が無いと CSP が落ちる。どれかが無ければ問題として返す。"""
    assert set(validate.DRIVER_FILES) == {"data/driver3d.ini", "driver_base_pos.knh", "animations/steer.ksanim"}
    bad = validate.validate(make_car(tmp_path, skip=(f,)))
    assert any(b == "無い: " + f for b in bad), bad


# ---- M2: 外装の足まわりの規約（DIR_ 方式）の検査。合成した kn5 の木で、正しい木は通り、1 か所ずつ壊すと指摘されること ----
import json

import numpy as np

HP = json.loads((Path(__file__).resolve().parent.parent / "design" / "hardpoints.json").read_text())
SEAT_TOP, SEAT_BOT = hardpoints.SPRING_SEAT_TOP, hardpoints.SPRING_SEAT_BOT   # 外装 01b のばね受け（倍率 1 で 0.072／0.032、倍率を掛けた値）
WHEELS = ("LF", "RF", "LR", "RR")


def kp(p):   # Blender(bx,by,bz) -> kn5(-bx, bz, by)
    return np.array([-p[0], p[2], p[1]], "f8")


def unit(v):
    return v / np.linalg.norm(v)


def frame_x(o, t):
    """原点 o、ローカル +X が t を向き、Y がなるべく上の行列（kn5 の世界）。"""
    x = unit(t - o)
    up = np.array([0.0, 1.0, 0.0]) if abs(x[1]) < 0.99 else np.array([0.0, 0.0, 1.0])
    z = unit(np.cross(x, up)); y = np.cross(z, x)
    M = np.eye(4); M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = x, y, z, o
    return M


def at(o):
    M = np.eye(4); M[:3, 3] = o
    return M


def rig_spec(w):
    """{名前: (親, 世界行列)}。設計書 §5 の表どおり。"""
    h = {k: kp(v) for k, v in HP["wheels"][w]["points"].items()}
    c = kp(HP["wheels"][w]["wheel_centre"])
    mid = lambda a, b: (h[a] + h[b]) / 2
    link = "TIEROD" if w[1] == "F" else "TOELINK"
    top, bot = h["DAMPER_TOP"], h["DAMPER_BOT"]
    dt = frame_x(top, bot)
    sp = np.eye(4); sp[:3, 0] = dt[:3, 1]; sp[:3, 1] = unit(bot - top); sp[:3, 2] = np.cross(sp[:3, 0], sp[:3, 1])
    sp[:3, 3] = top + SEAT_TOP * unit(bot - top)        # 外装 01b: 原点は上のばね受け（上アイから軸に沿って 0.072）
    return {
        "WHEEL_" + w: (None, at(c)), "SUSP_" + w: (None, at(c)),
        "ARM_UP_" + w: (None, frame_x(mid("ARM_UP_IN_F", "ARM_UP_IN_R"), h["ARM_UP_OUT"])),
        "ARM_LO_" + w: (None, frame_x(mid("ARM_LO_IN_F", "ARM_LO_IN_R"), h["ARM_LO_OUT"])),
        "DIR_ARM_UP_" + w: ("SUSP_" + w, at(h["ARM_UP_OUT"])), "DIR_ARM_LO_" + w: ("SUSP_" + w, at(h["ARM_LO_OUT"])),
        "DAMPER_TOP_" + w: (None, dt), "DIR_DAMPER_TOP_" + w: ("ARM_LO_" + w, at(bot)),
        "DAMPER_ROD_" + w: ("ARM_LO_" + w, frame_x(bot, top)), "DIR_DAMPER_ROD_" + w: (None, at(top)),
        "SPRING_" + w: ("DAMPER_TOP_" + w, sp),
        "SHAFT_" + w: (None, frame_x(h["SHAFT_IN"], h["SHAFT_OUT"])), "DIR_SHAFT_" + w: ("SUSP_" + w, at(h["SHAFT_OUT"])),
        "%s_%s" % (link, w): ("SUSP_" + w, frame_x(h["TIEROD_OUT"], h["TIEROD_IN"])),
        "DIR_%s_%s" % (link, w): (None, at(h["TIEROD_IN"])),
    }


def coil_mesh(name, length):
    """ローカル Y の 0〜length に伸びる細い三角形 1 枚（ばねの代わり）。"""
    v = np.zeros((3, 11), "<f4"); v[1, 1] = length; v[2, 0] = 0.04; v[2, 1] = length / 2
    m = kn5io.Node(2, name, 1); m.vertices = v.tobytes(); m.indices = [0, 1, 2]
    return m


def eye_length(w):
    return float(np.linalg.norm(np.subtract(HP["wheels"][w]["points"]["DAMPER_BOT"], HP["wheels"][w]["points"]["DAMPER_TOP"])))


def build_rig(world=None, parent=None, drop=(), extra=(), root_matrix=None, coil=None):
    """足まわりの木を作る。world/parent で 1 つのノードの世界行列・親を差し替え、drop で消し、extra で根の直下に空を足す。
    coil は {輪: ばねのメッシュの長さ}（既定は受けの間 = アイ間 − 0.104）。"""
    spec = {}
    for w in WHEELS:
        spec.update(rig_spec(w))
    for k, v in (world or {}).items():
        spec[k] = (spec[k][0], v)
    for k, v in (parent or {}).items():
        spec[k] = (v, spec[k][1])
    root = kn5io.Node(1, paths.CAR_NAME, 1, matrix=tuple(root_matrix if root_matrix is not None else IDENT))
    nodes, Wd = {}, {}
    names = [n for n in spec if n not in drop]
    while len(nodes) < len(names):            # 親が先にできるように何回か回す
        for n in names:
            p = spec[n][0]
            if n in nodes or (p is not None and p not in nodes):
                continue
            Wp = Wd[p] if p else np.eye(4)
            L = np.linalg.inv(Wp) @ spec[n][1]
            node = kn5io.Node(1, n, 1, matrix=tuple(float(x) for x in L.T.ravel()))
            nodes[n], Wd[n] = node, spec[n][1]
            (nodes[p].children if p else root.children).append(node)
    for w in WHEELS:
        sp = "SPRING_" + w
        if sp in nodes:
            L = (coil or {}).get(w, eye_length(w) - SEAT_TOP - SEAT_BOT)
            nodes[sp].children.append(coil_mesh("COIL_" + w, L))
    for n in extra:
        root.children.append(kn5io.Node(1, n, 1, matrix=IDENT))
    return root


def test_rig_ok():
    assert validate.rig_problems(build_rig(), HP) == []


def test_rig_empty_tree_flags_every_wheel():
    bad = validate.rig_problems(kn5io.Node(1, paths.CAR_NAME, 1, matrix=IDENT), HP)
    for w in WHEELS:
        for n in ("WHEEL_", "SUSP_", "ARM_UP_", "DIR_ARM_LO_", "DAMPER_ROD_", "DIR_SHAFT_", "SPRING_"):
            assert any(n + w in b for b in bad), (n + w, bad)


def test_rig_missing_dir_flagged():
    bad = validate.rig_problems(build_rig(drop=("DIR_SHAFT_LF",)), HP)
    assert any("DIR_SHAFT_LF" in b for b in bad), bad


def test_rig_orphan_dir_flagged():
    bad = validate.rig_problems(build_rig(extra=("DIR_FOO",)), HP)
    assert any("DIR_FOO" in b for b in bad), bad


def test_rig_damper_chain_parent_flagged():
    for n in ("DAMPER_ROD_RF", "DIR_DAMPER_TOP_RR"):
        bad = validate.rig_problems(build_rig(parent={n: "SUSP_" + n[-2:]}), HP)
        assert any(n in b and "ARM_LO_" + n[-2:] in b for b in bad), (n, bad)


def test_rig_wheel_not_at_root_flagged():
    bad = validate.rig_problems(build_rig(parent={"WHEEL_RR": "ARM_UP_RR"}), HP)
    assert any("WHEEL_RR" in b for b in bad), bad


def test_rig_flipped_axis_flagged():
    M = rig_spec("LR")["ARM_UP_LR"][1].copy()
    M[:3, 0] *= -1; M[:3, 2] *= -1                # Y まわりに 180°: kn5 +X が DIR_ の反対
    bad = validate.rig_problems(build_rig(world={"ARM_UP_LR": M}), HP)
    assert any("ARM_UP_LR" in b and "+X" in b for b in bad), bad


def test_rig_joint_off_by_2mm_flagged():
    M = rig_spec("LF")["ARM_LO_LF"][1].copy(); M[2, 3] += 0.002
    bad = validate.rig_problems(build_rig(world={"ARM_LO_LF": M}), HP)
    assert any("ARM_LO_LF" in b and "mm" in b for b in bad), bad
    M = rig_spec("RF")["DIR_TIEROD_RF"][1].copy(); M[0, 3] += 0.0005    # 0.5 mm は通る
    assert validate.rig_problems(build_rig(world={"DIR_TIEROD_RF": M}), HP) == []


def test_rig_spring_axis_flagged():
    M = rig_spec("LF")["SPRING_LF"][1].copy()
    M[:3, 1] *= -1; M[:3, 2] *= -1                # Y が下→上
    bad = validate.rig_problems(build_rig(world={"SPRING_LF": M}), HP)
    assert any("SPRING_LF" in b for b in bad), bad


def test_rig_spring_seat_rule():
    """外装 01b のばねの決まり: 原点が上のアイのまま（依頼 01 の決まり）・コイルがアイ間の長さ、は指摘する。
    受けの間の長さから 4 mm は通り、6 mm は指摘（SPRING_LEN_TOL 5 mm）。"""
    assert validate.SPRING_LEN_TOL == 0.005
    M = rig_spec("RF")["SPRING_RF"][1].copy(); M[:3, 3] = kp(HP["wheels"]["RF"]["points"]["DAMPER_TOP"])
    bad = validate.rig_problems(build_rig(world={"SPRING_RF": M}), HP)
    assert any("SPRING_RF" in b and "mm" in b for b in bad), bad
    bad = validate.rig_problems(build_rig(coil={"LR": eye_length("LR")}), HP)
    assert any("SPRING_LR" in b and "受け" in b for b in bad), bad
    seat = eye_length("RR") - SEAT_TOP - SEAT_BOT
    assert validate.rig_problems(build_rig(coil={"RR": seat + 0.004}), HP) == []
    assert any("SPRING_RR" in b for b in validate.rig_problems(build_rig(coil={"RR": seat + 0.006}), HP))
    M = rig_spec("LF")["SPRING_LF"][1].copy(); M[:3, 3] += 0.0015 * M[:3, 1]       # 軸に沿って 1.5 mm 下
    assert any("SPRING_LF" in b for b in validate.rig_problems(build_rig(world={"SPRING_LF": M}), HP))


def test_rig_scaled_dummy_flagged():
    M = rig_spec("RR")["SHAFT_RR"][1].copy(); M[:3, :3] *= 1.1
    bad = validate.rig_problems(build_rig(world={"SHAFT_RR": M}), HP)
    assert any("SHAFT_RR" in b for b in bad), bad


def test_rig_root_not_identity_flagged():
    R = np.eye(4); R[1, 3] = 0.1
    bad = validate.rig_problems(build_rig(root_matrix=tuple(R.T.ravel())), HP)
    assert any("根" in b for b in bad), bad


def test_material_names_checked():
    defs = {"paint": {}}
    k = kn5io.Kn5(5, None, [], [kn5io.Mat("paint", "ksPerPixel", 0, 0, 0), kn5io.Mat("foo", "ksPerPixel", 0, 0, 0)],
                  kn5io.Node(1, paths.CAR_NAME, 1, matrix=IDENT))
    bad = validate.material_problems(k, defs)
    assert len(bad) == 1 and "foo" in bad[0]


def two_sided_kn5(both):
    v = np.zeros((3, 11), "<f4"); v[1, 0] = 1; v[2, 2] = 1
    m = kn5io.Node(2, "Canopy", 1); m.vertices = v.tobytes()
    m.indices = [0, 1, 2] + ([0, 2, 1] if both else [])
    m.matid = 0
    return kn5io.Kn5(5, None, [], [kn5io.Mat("canopy_blue", "ksWindscreen", 1, 0, 0)],
                     kn5io.Node(1, paths.CAR_NAME, 1, children=[m], matrix=IDENT))


def test_canopy_two_sided_checked():
    assert validate.two_sided_problems(two_sided_kn5(True)) == []
    bad = validate.two_sided_problems(two_sided_kn5(False))
    assert len(bad) == 1 and "Canopy" in bad[0]


def test_lods_ini_files_checked(tmp_path):
    car = make_car(tmp_path)
    (car / "data" / "lods.ini").write_text("[LOD_0]\nFILE=%s\nIN=0\nOUT=12\n\n[LOD_1]\nFILE=%s_lod_b.kn5\nIN=12\nOUT=40\n"
                                           % (paths.CAR_NAME, paths.CAR_NAME))
    bad = validate.validate(car)
    assert any("%s_lod_b.kn5" % paths.CAR_NAME in b for b in bad), bad


def test_lod_b_tree_must_match():
    a = build_rig()
    assert validate.same_dummy_tree(a, build_rig()) == []
    bad = validate.same_dummy_tree(a, build_rig(drop=("DIR_ARM_UP_LF",)))
    assert any("DIR_ARM_UP_LF" in b for b in bad), bad
    bad = validate.same_dummy_tree(a, build_rig(parent={"DAMPER_ROD_LF": "SUSP_LF"}))
    assert any("DAMPER_ROD_LF" in b for b in bad), bad


def test_solid_skin_paint_flagged(tmp_path):
    """スキンの paint.dds は主 kn5 の同名の絵を AC が差し替える。大きさが違うもの・（外装で）1 色のものは指摘する。"""
    import numpy as np
    import textures
    rng = np.random.default_rng(0)
    livery = textures.dds_from_rgba(rng.integers(0, 255, (16, 16, 4), dtype=np.uint8))
    k = kn5io.Kn5(5, None, [kn5io.Tex(1, "paint.dds", livery)], [], kn5io.Node(1, "r", 1, matrix=IDENT))
    sk = tmp_path / "skins" / "0"
    sk.mkdir(parents=True)
    (sk / "paint.dds").write_bytes(textures.dds_bytes(16, (235, 120, 20, 255)))
    bad = validate.skin_texture_problems(tmp_path, k)
    assert len(bad) == 1 and "1 色" in bad[0], bad
    assert validate.skin_texture_problems(tmp_path, k, box=True) == []
    (sk / "paint.dds").write_bytes(textures.dds_bytes(64, (235, 120, 20, 255)))
    assert any("大きさ" in b for b in validate.skin_texture_problems(tmp_path, k)), "size"
    (sk / "paint.dds").write_bytes(livery)
    assert validate.skin_texture_problems(tmp_path, k) == []


def _knh_with_hip(path, hip):
    """全骨が単位行列で、置き場の骨（DRIVER_HIP_BONE）だけ世界の位置 hip に置いた knh（その子は一緒に動く）。"""
    import knh
    import numpy as np
    from cockpit_points import DRIVER_HIP_BONE as HIP_BONE
    from driver_skeleton import BONES
    nodes = {}
    for n, p in BONES:
        m = np.eye(4)
        if n == HIP_BONE:
            m[3, :3] = hip
        nodes[n] = knh.KnhNode(n, tuple(m.ravel()))
        if p:
            nodes[p].children.append(nodes[n])
    knh.write(nodes[BONES[0][0]], path)


def test_driver_hip_checked_against_cockpit_points(tmp_path):
    """置き場の骨（cockpit_points.DRIVER_HIP_BONE）が cockpit_points.DRIVER_HIP から HIP_TOL を超えて離れていたら指摘する。運転手の kn5 が無いのも指摘。"""
    import numpy as np
    import cockpit_points
    car = make_car(tmp_path)
    _knh_with_hip(car / "driver_base_pos.knh", cockpit_points.DRIVER_HIP)
    bad = validate.driver_problems(car)
    assert not [b for b in bad if "置き場の骨" in b], bad
    assert any("運転手の kn5 が無い" in b for b in bad)
    _knh_with_hip(car / "driver_base_pos.knh", np.array(cockpit_points.DRIVER_HIP) + [0.0, 0.03, 0.0])
    assert any("driver_base_pos.knh の置き場の骨" in b for b in validate.driver_problems(car))
