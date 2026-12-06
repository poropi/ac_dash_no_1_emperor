"""車の諸元の 1 か所化。値は tools/spec.json（{"v", "src"}、src は user / image / assumption）。
出典: ~/Documents/develop/ac_kanachu_bus/tools/spec.py の load()。derived() はこの車用（Blender 座標）。

倍率（2026-11-29 ユーザー決定、docs/progress/m3_scale_study.md）: spec.json の "scale" に車全体の一様な倍率（1.30）を持つ。
spec.json の長さの値は倍率 1 の元の値（ユーザー指定の全長 2.80 m など）のまま残し、load() が LENGTHS のキーにだけ倍率を掛ける。
倍率は原点（前後車軸の中点の真下の地面）まわりで、形と比率は変えない。長さでない値（質量・出力・回転数・比・空力係数・速度）は掛けない。
spec.json を直に読む所（tools/ac/summarize.py）も values() を通す。倍率を変えるときは spec.json の "scale" だけを変える。"""
import json
from pathlib import Path

PATH = Path(__file__).resolve().parent / "spec.json"

# 長さの次元を持つキー（倍率を掛ける）。rim_inch はインチだが長さなので掛ける（14 → 18.2）
LENGTHS = ("length", "width", "height", "wheelbase", "tyre_diameter_f", "tyre_diameter_r", "ground_clearance",
           "rim_inch", "tyre_width_f", "tyre_width_r", "axle_rise_r_image", "track_f", "track_r", "travel_f", "travel_r")
# 長さでないキー（倍率を掛けない）。tests/test_spec.py が、全キーがどちらか一方に入っていることを確かめる
UNSCALED = ("scale", "mass_body", "driver_mass", "cg_front", "power_kw", "power_rpm", "torque_peak", "torque_rpm",
            "idle_rpm", "limiter_rpm", "gearbox", "gear_count", "drive", "awd_front_share", "travel_bump_share",
            "cd", "abs", "top_speed_kmh")


def _raw():
    return json.load(open(PATH))


def scale(raw=None):
    """車全体の倍率（spec.json の "scale"。無ければ 1）。"""
    raw = _raw() if raw is None else raw
    return raw["scale"]["v"] if "scale" in raw else 1.0


def scaled(v, k=None):
    """倍率 1 の長さ v を、倍率を掛けた値にする（spec に無い直書きの長さ用）。小数 9 桁に丸めて浮動小数の端数を消す。"""
    return round(v * (scale() if k is None else k), 9)


def values(raw):
    """spec.json の中身（{"key": {"v", "src"}}）から値の dict を作る。LENGTHS には倍率を掛ける。"""
    k = scale(raw)
    return {key: (scaled(e["v"], k) if key in LENGTHS else e["v"]) for key, e in raw.items()}


def load():
    """倍率を掛けた諸元（ツールが使うのはこれ）。"""
    return values(_raw())


def base():
    """倍率 1 の元の値（spec.json に書いてある値そのまま）。"""
    return {k: e["v"] for k, e in _raw().items()}


def derived(s):
    """Blender 座標（Z 上・+Y 前、原点は前後車軸の中点の真下の地面）。
    後輪が大きいので、車輪中心の高さ（= 半径）は前後で違う。"""
    r_f, r_r = s["tyre_diameter_f"] / 2, s["tyre_diameter_r"] / 2
    return {
        "r_f": r_f, "r_r": r_r,
        "axle_y_f": s["wheelbase"] / 2, "axle_y_r": -s["wheelbase"] / 2,
        "wheel_z_f": r_f, "wheel_z_r": r_r,
    }
