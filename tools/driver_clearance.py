"""ハンドルを回す腕（steer.ksanim）と、体・運転席・回るハンドルとのすき間を測る。

  python3 tools/driver_clearance.py --car build/dash_emperor --driver-kn5 build/driver/dash_emperor_driver.kn5
  （steer.ksanim の全コマで、腕（上腕・前腕・手袋）の頂点から各相手の三角形までの最短距離を出す）

測り方:
  - 運転手の体（BODY・GLOVES）は、kn5 に書き出したバインド行列（骨ごとの逆行列）と、ksanim のコマの骨の世界行列で動かす（線形の皮膚）。
  - 腕の点 = BODY のうち、いちばん重い骨が RIG_Arm_<側> の子孫（上腕・前腕）の頂点と、GLOVES のうち同じ側の手の骨の頂点。
  - 相手は三角形で持ち、1 辺が SPLIT_EDGE を超える三角形は 4 つに割ってから（何度でも）、腕の点に近い重心の三角形 K_NEAREST 個だけ
    正確な点と三角形の距離を取る（風防・計器盤の大きい三角形でも最短点を取りこぼさない）。
  - 相手:
      脚・腹  … BODY のうち、いちばん重い骨が RIG_Center・RIG_Hips・脚（Leg・Shin・Hill・Foot）の三角形（腿・膝・腹。04b の「腿・膝・腹」）
      胴      … BODY のうち RIG_Cest・RIG_Clave・RIG_Nek の三角形（胸。上腕の付け根は胸に接しているので、手袋と前腕だけを測る）
      頭      … 頭の骨に付く固定メッシュ（ヘルメット・バイザー・首。driver_skeleton.HEAD_MESHES と首）。上がる手を手前へ引く所で近づく
      反対の腕 … 反対側の腕の点（点どうしの距離）
      運転席  … 車の主 kn5 の、STEER_HR の下に無いメッシュ（計器盤・風防・ケージ・内張り・座席・ベルト・シフト・コラム…）
      ハンドル … STEER_HR の下のメッシュ（リム・スポーク・ボス）。コマの角度 θ だけ軸まわりに回したもの（腕の点を −θ 回して比べる）
  - コマ i のハンドルの角度は driver_steer.frame_angle（コマ 0 = 右いっぱい）。
"""
import argparse
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
import driver_pose as dp  # noqa: E402
import kn5io  # noqa: E402
import ksanim  # noqa: E402
from driver_skeleton import BONES  # noqa: E402

P = "DRIVER:"
SPLIT_EDGE = 0.02          # これより長い辺を持つ三角形は割る [m]
K_NEAREST = 12             # 腕の点ごとに正確な距離を取る三角形の数（重心の近い順）
LOWER_BONES = {P + "RIG_Center", P + "RIG_Hips"} | {P + "RIG_%s_%s" % (b, a) for b in ("Leg", "Shin", "Hill", "Foot") for a in "LR"}
TORSO_BONES = {P + "RIG_Cest", P + "RIG_Nek", P + "RIG_Clave_L", P + "RIG_Clave_R"}
STEER_NODE = "STEER_HR"


# ---------- 皮膚 ----------
class Skin:
    """運転手 kn5 の骨で動くメッシュ（名前が DRIVER:BODY・DRIVER:GLOVES で始まるもの）をまとめたもの。"""

    def __init__(self, kn5_path):
        k = kn5io.read(str(kn5_path))
        self.parts = []
        base = 0
        tris, dom_all, mesh_all = [], [], []
        for n in kn5io.walk(k.root):
            if n.cls != 3 or not (n.name.startswith(P + "BODY") or n.name.startswith(P + "GLOVES")):
                continue
            V = np.frombuffer(n.vertices, "<f4").reshape(-1, 19).astype(float)
            names = [b for b, _ in n.bones]
            inv = np.stack([np.frombuffer(m, "<f4").reshape(4, 4).astype(float) for _, m in n.bones])
            self.parts.append((np.c_[V[:, :3], np.ones(len(V))], V[:, 11:15], V[:, 15:19].astype(int), names, inv))
            tris.append(np.array(n.indices, dtype=int).reshape(-1, 3) + base)
            dom_all.append(np.array(names, dtype=object)[V[:, 15].astype(int)])
            mesh_all.append(np.full(len(V), n.name, dtype=object))
            base += len(V)
        self.tris = np.vstack(tris)
        self.dom = np.concatenate(dom_all)
        self.mesh = np.concatenate(mesh_all)
        # 頭の固定メッシュ（レストの世界の三角形）と、レストの頭の骨の世界行列。pose の頭の骨で動かす（head_tris）
        import validate
        self.head = [T for name, _m, T in validate.world_triangles(k)
                     if name.startswith((P + "HELMET", P + "VISOR", P + "NECK"))]
        self.head_rest = np.asarray(dp.fk(dp.rest_from_kn5(kn5_path))[P + "RIG_Head"])

    def head_tris(self, W):
        """頭の固定メッシュの三角形を、骨の世界行列 W（行ベクトル規約）の頭の骨で動かしたもの。"""
        M = np.linalg.inv(self.head_rest) @ np.asarray(W[P + "RIG_Head"])
        return [(np.c_[T.reshape(-1, 3), np.ones(T.size // 3)] @ M)[:, :3].reshape(-1, 3, 3) for T in self.head]

    def pose(self, W):
        """骨名 -> 世界行列（行ベクトル規約）で動かした全頂点 (N, 3)。"""
        out = []
        for Ph, w, idx, names, inv in self.parts:
            M = np.stack([inv[i] @ np.asarray(W[nm]) for i, nm in enumerate(names)])     # (骨, 4, 4)
            acc = np.zeros((len(Ph), 3))
            for j in range(4):
                acc += w[:, j:j + 1] * np.einsum("ni,nij->nj", Ph, M[idx[:, j]])[:, :3]
            out.append(acc)
        return np.vstack(out)

    def arm_mask(self, a):
        """a 側の腕の頂点（上腕・前腕・手・指がいちばん重い骨）。"""
        arm = set(dp._desc(P + "RIG_Arm_" + a))
        return np.array([d in arm for d in self.dom])

    def glove_forearm_mask(self, a):
        keep = set(dp._desc(P + "RIG_ForeArm_" + a))
        return np.array([d in keep for d in self.dom])

    def tri_mask(self, bones):
        """3 頂点のいちばん重い骨がすべて bones に入る三角形。"""
        m = np.array([d in bones for d in self.dom])
        return m[self.tris].all(axis=1)


# ---------- 点と三角形 ----------
def split_tris(T, max_edge=SPLIT_EDGE):
    """(n, 3, 3) の三角形を、どの辺も max_edge 以下になるまで 4 つに割る。"""
    out = []
    while len(T):
        e = np.max(np.linalg.norm(T - np.roll(T, 1, axis=1), axis=2), axis=1)
        out.append(T[e <= max_edge])
        B = T[e > max_edge]
        if not len(B):
            break
        a, b, c = B[:, 0], B[:, 1], B[:, 2]
        ab, bc, ca = (a + b) / 2, (b + c) / 2, (c + a) / 2
        T = np.concatenate([np.stack(x, 1) for x in ((a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca))])
    return np.concatenate(out) if out else np.zeros((0, 3, 3))


def point_tri_dist(p, a, b, c):
    """点 p と三角形 abc の距離（すべて (n, 3)、行ごと）。Ericson の最近点。"""
    ab, ac, ap = b - a, c - a, p - a
    d1, d2 = (ab * ap).sum(1), (ac * ap).sum(1)
    bp = p - b
    d3, d4 = (ab * bp).sum(1), (ac * bp).sum(1)
    cp = p - c
    d5, d6 = (ab * cp).sum(1), (ac * cp).sum(1)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    den = va + vb + vc
    den = np.where(np.abs(den) < 1e-18, 1e-18, den)
    v, w = vb / den, vc / den
    q = a + ab * v[:, None] + ac * w[:, None]                                  # 面の内側
    with np.errstate(divide="ignore", invalid="ignore"):
        r_ab = np.clip(d1 / np.where(d1 - d3 == 0, 1, d1 - d3), 0, 1)
        r_ac = np.clip(d2 / np.where(d2 - d6 == 0, 1, d2 - d6), 0, 1)
        r_bc = np.clip((d4 - d3) / np.where((d4 - d3) + (d5 - d6) == 0, 1, (d4 - d3) + (d5 - d6)), 0, 1)
    cand = [q, a + ab * r_ab[:, None], a + ac * r_ac[:, None], b + (c - b) * r_bc[:, None]]
    inside = (va >= 0) & (vb >= 0) & (vc >= 0)
    dist = [np.linalg.norm(p - x, axis=1) for x in cand]
    edge = np.min(dist[1:], axis=0)
    return np.where(inside, dist[0], edge)


class Obstacle:
    """三角形の集まり（割ったもの）。dist(points) = 各点から最も近い三角形までの距離と、その三角形の名前。"""

    def __init__(self, tris, labels):
        parts, labs = [], []
        for T, lab in zip(tris, labels):
            S = split_tris(np.asarray(T, dtype=float))
            parts.append(S)
            labs += [lab] * len(S)
        self.T = np.concatenate(parts) if parts else np.zeros((0, 3, 3))
        self.labels = np.array(labs, dtype=object)
        self.tree = cKDTree(self.T.mean(axis=1)) if len(self.T) else None

    def dist(self, pts):
        pts = np.asarray(pts, dtype=float)
        if self.tree is None or not len(pts):
            return np.full(len(pts), np.inf), np.full(len(pts), None, dtype=object)
        k = min(K_NEAREST, len(self.T))
        _, J = self.tree.query(pts, k=k)
        J = J.reshape(len(pts), k)
        P_ = np.repeat(pts, k, axis=0)
        T = self.T[J.ravel()]
        d = point_tri_dist(P_, T[:, 0], T[:, 1], T[:, 2]).reshape(len(pts), k)
        j = d.argmin(axis=1)
        return d[np.arange(len(pts)), j], self.labels[J[np.arange(len(pts)), j]]


# ---------- 車の運転席 ----------
def cockpit_obstacles(car_kn5, center, radius=0.9):
    """車の主 kn5 から (運転席の固定物, ハンドル) の Obstacle。center から radius 以内に頂点があるメッシュだけ。"""
    import validate
    k = kn5io.read(str(car_kn5))
    idx = validate._index(k.root)
    fixed, ft, wheel, wt = [], [], [], []
    for name, mat, T in validate.world_triangles(k):
        if np.linalg.norm(T.reshape(-1, 3) - center, axis=1).min() > radius:
            continue
        p, under = idx[name][1], False
        while p is not None:
            if p.name == STEER_NODE:
                under = True
                break
            p = idx[p.name][1] if p.name in idx else None
        (wheel if under else fixed).append(T)
        (wt if under else ft).append(name)
    return Obstacle(fixed, ft), Obstacle(wheel, wt)


# ---------- 全コマ ----------
def frame_worlds(tracks, i):
    return dp.fk({n: ksanim.to_matrix(f[i]) for n, f in tracks.items() if n in dict(BONES)})


def measure(tracks, skin, cockpit, lock_deg, frames_idx=None, car_kn5=None, free=None):
    """コマごとのすき間（m）。返り値: [{i, theta, (相手, 側) -> (距離, 相手の名前)}]。
    free: 手 -> コマごとの「離れている」真偽（driver_steer.regrip_plan の結果）。離れている手だけハンドルとのすき間を測る。"""
    import driver_steer as ds
    frames = len(next(iter(tracks.values())))
    frames_idx = range(frames) if frames_idx is None else frames_idx
    c = np.array(cockpit["wheel_center"], dtype=float)
    axis = dp.unit(np.array(cockpit["wheel_axis"], dtype=float))
    lower = skin.tri_mask(LOWER_BONES)
    torso = skin.tri_mask(TORSO_BONES)
    W0 = frame_worlds(tracks, frames // 2)
    V0 = skin.pose(W0)                                      # 脚・腹・胴は全コマで動かない（腕と指の骨だけが動く）
    lower_obs = Obstacle([V0[skin.tris[lower]]], ["脚・腹"])
    torso_obs = Obstacle([V0[skin.tris[torso]]], ["胴"])
    head_obs = Obstacle(skin.head_tris(W0), ["頭"] * len(skin.head)) if skin.head else None
    arm = {a: skin.arm_mask(a) for a in "LR"}
    gf = {a: skin.glove_forearm_mask(a) for a in "LR"}
    fixed = wheel = None
    if car_kn5 is not None:
        fixed, wheel = cockpit_obstacles(car_kn5, c)
    out = []
    for i in frames_idx:
        th = ds.frame_angle(i, lock_deg, frames)
        V = skin.pose(frame_worlds(tracks, i))
        row = {"i": i, "theta": th}
        for a in "LR":
            o = "R" if a == "L" else "L"
            d, lab = lower_obs.dist(V[arm[a]])
            row[("脚・腹", a)] = (float(d.min()), lab[d.argmin()])
            d, lab = torso_obs.dist(V[gf[a]])
            row[("胴", a)] = (float(d.min()), lab[d.argmin()])
            if head_obs is not None:
                d, lab = head_obs.dist(V[arm[a]])
                row[("頭", a)] = (float(d.min()), lab[d.argmin()])
            dd, _ = cKDTree(V[arm[o]]).query(V[arm[a]])
            row[("反対の腕", a)] = (float(dd.min()), "腕")
            if fixed is not None:
                d, lab = fixed.dist(V[arm[a]])
                row[("運転席", a)] = (float(d.min()), lab[d.argmin()])
                if free is None or free[a][i]:
                    R = dp.rot_axis(axis, np.radians(-th))
                    Q = (V[gf[a]] - c) @ R.T + c
                    d, lab = wheel.dist(Q)
                    row[("ハンドル", a)] = (float(d.min()), lab[d.argmin()])
        out.append(row)
    return out


def main():
    import cockpit_points
    import driver
    ap = argparse.ArgumentParser()
    ap.add_argument("--car", required=True, help="組み立てた車のフォルダ（animations/steer.ksanim と主 kn5）")
    ap.add_argument("--driver-kn5", required=True)
    ap.add_argument("--frames", default=None, help="コマの番号（カンマ区切り）。既定は全コマ")
    a = ap.parse_args()
    car = Path(a.car)
    tracks = ksanim.read(car / "animations" / "steer.ksanim")
    idx = [int(x) for x in a.frames.split(",")] if a.frames else None
    rows = measure(tracks, Skin(a.driver_kn5), cockpit_points.driver_cockpit(), driver.STEER_ANIM_LOCK_DEG, idx,
                   car / (car.name + ".kn5"))
    for r in rows:
        print("コマ %3d θ %+6.1f  " % (r["i"], r["theta"]) + "  ".join(
            "%s%s %.1f mm(%s)" % (k[0], k[1], 1000 * v[0], v[1]) for k, v in r.items() if isinstance(k, tuple)))


if __name__ == "__main__":
    main()
