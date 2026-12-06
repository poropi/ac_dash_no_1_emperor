"""車全体の倍率（2026-11-29 ユーザー決定。tools/spec.json の scale = 1.30、docs/progress/m3_scale_study.md）。

design/hardpoints.json の全点・輪の中心・タイヤ半径・ばね（coil_r・wire・outer_r）が、拡大前の JSON の
ちょうど倍率倍（原点 = 前後車軸の中点の真下の地面まわり）であることを、誤差 0.1 mm 以内で確かめる。
拡大前の JSON は tests/fixtures/hardpoints_scale1_4ef1ddc.json（feat/m3 4ef1ddc の design/hardpoints.json をそのまま写した物。
git show HEAD は拡大のコミットの後では新しい JSON を指すので使わない）。
"""
import json
from pathlib import Path

import pytest

import hardpoints
import spec

ROOT = Path(__file__).resolve().parent.parent
BASE = json.loads((ROOT / "tests" / "fixtures" / "hardpoints_scale1_4ef1ddc.json").read_text())
TOL = 1e-4          # 0.1 mm


def pairs(old, new):
    """(場所, 拡大前の値, 今の値) を全部並べる。キーの組が同じであることも確かめる。"""
    assert set(new["wheels"]) == set(old["wheels"])
    for w, e in old["wheels"].items():
        assert set(new["wheels"][w]["points"]) == set(e["points"]), w
        for i, (a, b) in enumerate(zip(e["wheel_centre"], new["wheels"][w]["wheel_centre"])):
            yield "%s wheel_centre[%d]" % (w, i), a, b
        for k, p in e["points"].items():
            for i, (a, b) in enumerate(zip(p, new["wheels"][w]["points"][k])):
                yield "%s %s[%d]" % (w, k, i), a, b
    assert set(new["tyre_radius"]) == set(old["tyre_radius"])
    for k, a in old["tyre_radius"].items():
        yield "tyre_radius " + k, a, new["tyre_radius"][k]
    assert set(new["spring"]) == set(old["spring"])
    for k, a in old["spring"].items():
        yield "spring " + k, a, new["spring"][k]


def test_scale_is_130():
    assert spec.scale() == 1.30


def test_hardpoints_json_is_scaled_base():
    """コミットしてある design/hardpoints.json が、拡大前の JSON の倍率倍（0.1 mm 以内）。"""
    new = json.loads((ROOT / "design" / "hardpoints.json").read_text())
    k = spec.scale()
    rows = list(pairs(BASE, new))
    assert len(rows) == 161          # 4 輪 ×（輪の中心 3 ＋ 12 点 × 3）＋ タイヤ半径 2 ＋ ばね 3
    worst = max(rows, key=lambda r: abs(r[2] - k * r[1]))
    assert abs(worst[2] - k * worst[1]) <= TOL, worst


def test_export_now_is_scaled_base(tmp_path):
    """今の spec と hardpoints.py で書き出しても同じ（JSON を作り直し忘れていない、定数の掛け忘れが無い）。"""
    hardpoints.export(spec.load(), tmp_path)
    new = json.loads((tmp_path / "hardpoints.json").read_text())
    k = spec.scale()
    for where, a, b in pairs(BASE, new):
        assert b == pytest.approx(k * a, abs=TOL), where
    assert new == json.loads((ROOT / "design" / "hardpoints.json").read_text())


def test_base_json_is_scale_one():
    """基準の JSON は拡大前の値（例: 左前の輪の中心 (−0.64, 0.875, 0.315)、前のタイヤ半径 0.315、ばねの外側の半径 0.049）。"""
    assert BASE["wheels"]["LF"]["wheel_centre"] == [-0.64, 0.875, 0.315]
    assert BASE["tyre_radius"] == {"f": 0.315, "r": 0.355}
    assert BASE["spring"]["outer_r"] == pytest.approx(0.049)
