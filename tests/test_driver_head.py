"""運転手の頭と首（本物のモデル）。出典: ~/Documents/develop/ac_kanachu_bus/tests/test_driver_head.py の考え方
（AC が [HEAD_MOVEMENT] で回す首・頭の軸、首の肌を頭の骨の固定メッシュにしたときのずれ）をこの車の着座で見る。"""
import copy
import subprocess
from pathlib import Path

import numpy as np
import pytest

import cockpit_points as cp
import driver
import driver_pose as dp
import driver_posed
import driver_steer as ds
import kn5io
import paths
from driver_skeleton import NECK_MESH

ROOT = Path(__file__).resolve().parent.parent
REAL_BLEND = ROOT / "design/driver/dash_emperor_driver.blend"
pytestmark = pytest.mark.skipif(not (paths.BLENDER and Path(paths.BLENDER).exists() and REAL_BLEND.exists()),
                                reason="Blender か本物のモデルが無い")


@pytest.fixture(scope="module")
def posed(tmp_path_factory):
    kn5 = tmp_path_factory.mktemp("head") / "dash_emperor_driver.kn5"
    r = subprocess.run([paths.BLENDER, "-b", str(REAL_BLEND), "--python", str(ROOT / "tools/driver_to_kn5.py"), "--",
                        "--out", str(kn5)], capture_output=True, text=True)
    assert kn5.exists(), r.stdout[-800:] + r.stderr[-800:]
    rest, eye_local, toe = dp.load_driver(kn5)
    c = cp.driver_cockpit()
    seated = dp.solve_seated(rest, c, eye_local, toe=toe)
    tracks = ds.build_steer(seated, rest, c, driver.STEER_ANIM_LOCK_DEG, driver.FRAMES, driver.GRIP_DOWN_DEG)
    return kn5io.read(str(kn5)), rest, seated, tracks


def nearest(p, q, chunk=256):
    """p の各点から q のいちばん近い点までの距離。"""
    out = []
    for s in range(0, len(p), chunk):
        out.append(np.sqrt(((p[s:s + chunk, None, :] - q[None, :, :]) ** 2).sum(-1).min(1)))
    return np.concatenate(out)


def test_neck_and_head_axes_upright_every_frame(posed):
    """座った姿勢と steer.ksanim の全コマで、首（RIG_Nek）と頭（RIG_Head）の世界の回転は単位行列（Y 上・Z 前）。
    AC が [HEAD_MOVEMENT] の YAW で首を回すと、鉛直の軸のまわりに顔を向ける（上体は約 30° 寝ている）。"""
    _, _, seated, tracks = posed
    worlds = [dp.fk(seated)] + [driver_posed.steer_worlds(tracks, i) for i in range(len(tracks["DRIVER:RIG_Nek"]))]
    for W in worlds:
        for b in ("DRIVER:RIG_Nek", "DRIVER:RIG_Head"):
            assert np.allclose(W[b][:3, :3], np.eye(3), atol=1e-5), b
    chest_up = dp.fk(seated)["DRIVER:RIG_Cest"][1, :3]
    # 胸は鉛直から 25〜35° 後ろへ（依頼 04b の作者の着座は鉛直から 30.00° の背もたれ。03c は約 38°）
    assert 25 < np.degrees(np.arccos(chest_up[1])) < 35


def test_hidden_parts_exist_and_neck_seam(posed):
    """driver3d.ini で隠すヘルメット・バイザー・首は頭の骨の下にある（種類 1 か 2）。
    首の部品（頭の骨の固定メッシュ）は、そのままだと座った姿勢で下端が襟から離れる（03b の姿勢で 24 mm -> 82 mm）。
    driver_pose.bake_neck で座った姿勢の形に曲げると、下端の輪と体・上端の輪とヘルメットのいちばん近い頂点までの距離が、
    レストと 2 mm 以内で同じになる（曲げないと下端が 40 mm 以上離れる）。steer.ksanim の端のコマでも同じ。"""
    k, rest, seated, tracks = posed
    head = next(n for n in kn5io.walk(k.root) if n.name == "DRIVER:RIG_Head")
    assert {c.name for c in head.children} == set(driver.HIDE)
    assert all(c.cls in (1, 2) for c in head.children)

    def gaps(kk, W, sel):
        m = driver_posed.posed_meshes(kk, W)
        body = np.vstack([v for n, v in m.items() if n.startswith("DRIVER:BODY")])
        helm = np.vstack([v for n, v in m.items() if n.startswith(("DRIVER:HELMET", "DRIVER:VISOR"))])
        v = m[NECK_MESH]
        return nearest(v[sel[0]], body).max(), nearest(v[sel[1]], helm).max()
    n0 = driver_posed.posed_meshes(k, dp.fk(rest))[NECK_MESH]
    sel = (n0[:, 1] < n0[:, 1].min() + 0.01, n0[:, 1] > n0[:, 1].max() - 0.01)
    r = gaps(k, dp.fk(rest), sel)
    raw = gaps(k, dp.fk(seated), sel)
    baked = dp.bake_neck(copy.deepcopy(k), rest, seated)
    worlds = [dp.fk(seated)] + [driver_posed.steer_worlds(tracks, i) for i in (0, driver.FRAMES - 1)]
    got = [gaps(baked, W, sel) for W in worlds]
    print("首の下端-体 / 上端-ヘルメット: レスト %.1f / %.1f mm、曲げない %.1f / %.1f mm、曲げた %s mm"
          % (1000 * r[0], 1000 * r[1], 1000 * raw[0], 1000 * raw[1], [tuple(round(1000 * x, 1) for x in g) for g in got]))
    assert raw[0] > r[0] + 0.015                                         # 曲げないと離れる（この検査が空振りでない）
    for g in got:
        assert abs(g[0] - r[0]) < 0.002 and abs(g[1] - r[1]) < 0.002
