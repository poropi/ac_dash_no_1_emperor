"""design/requests/01_exterior.md（astra への外装の依頼文）と、書き出し側の決まりの突き合わせ。"""
import json
import re
from pathlib import Path

import textures

ROOT = Path(__file__).resolve().parents[1]
REQ = ROOT / "design" / "requests" / "01_exterior.md"


def request_materials():
    """依頼文の「**マテリアル名**（この名前だけを使う）: …」の行から、`…` で囲んだ名前を拾う（interior_* は除く）。"""
    line = next(l for l in REQ.read_text(encoding="utf8").splitlines() if l.startswith("- **マテリアル名**"))
    return {n for n in re.findall(r"`([a-z_*]+)`", line) if not n.startswith("interior_")}


def test_request_material_list_is_parsed():
    names = request_materials()
    assert {"paint", "canopy_blue", "plastic_white", "metal", "tyre", "rim"} <= names
    assert not any(n.startswith("interior_") for n in names)


def test_request_materials_exist_in_materials_json():
    """依頼文に書いた名前が materials.json に無いと、blend_to_kn5.py が「material X not in materials.json」で止まる（M2）。"""
    defs = json.loads((ROOT / "tools" / "materials.json").read_text(encoding="utf8"))
    missing = sorted(request_materials() - set(defs))
    assert not missing, f"materials.json に無い: {missing}"


def test_request_material_textures_are_defaults():
    """collect_textures は tex の dds が無いと止まる。依頼文のマテリアルの dds は既定テクスチャ（textures.DEFAULTS）にあること。"""
    defs = json.loads((ROOT / "tools" / "materials.json").read_text(encoding="utf8"))
    for name in request_materials():
        for _slot, _idx, tname in defs[name]["tex"]:
            assert tname in textures.DEFAULTS, f"{name}: {tname} が textures.DEFAULTS に無い"


def test_canopy_is_transparent_blue():
    """キャノピーはバスの glass と同じ作り（ksWindscreen・blend 1）で、テクスチャが青く半透明。"""
    defs = json.loads((ROOT / "tools" / "materials.json").read_text(encoding="utf8"))
    c = defs["canopy_blue"]
    assert c["shader"] == "ksWindscreen" and c["blend"] == 1
    r, g, b, a = textures.DEFAULTS[c["tex"][0][2]][1]
    assert b > r and b > g and 0 < a < 255


def test_request_states_steer_lock_and_damper_envelope():
    """前輪の切れ角（外 22°・内 23.9°）は前のダンパーとのすき間で決めた（physics.steer_lock）。依頼文にその制約があること。"""
    t = REQ.read_text(encoding="utf8")
    assert "22°" in t and "23.9°" in t
    assert "0.54" in t            # 前輪の内側の面の |X|
    assert "0.049 m 以内" in t    # ダンパーの軸からの半径（ばねの外側の面 hardpoints.SPRING_OUTER_R）
