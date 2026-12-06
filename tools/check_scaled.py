"""2 つの .blend が「原点まわりの一様な拡大」だけの違いかを調べる（Blender の中で動かす）。

    blender -b --python tools/check_scaled.py -- \
        --old OLD.blend --new NEW.blend --scale 1.30 [--tol 0.0001] [--json OUT.json]

旧版は `git show HEAD:design/exterior/dash_emperor_exterior.blend > /tmp/old.blend` などで取り出す。

調べること（どれか 1 つでも外れたら終了コード 1）:
- オブジェクトの名前・種類・親（名前・種類・骨）が一致する。
- メッシュは、評価後（モディファイア込み）の頂点数・面数・三角形数が一致し、
  世界座標の頂点が「旧 × scale」から tol 以内。
- UV の層の名前と値、マテリアルの並びが一致する。
- 全オブジェクトの世界行列の 3×3（回転と拡大）が旧と一致し、位置が「旧 × scale」から tol 以内。
  拡大はメッシュと位置に焼き込む。オブジェクトの拡大（scale ≠ 1）で済ませた場合はここで落ちる。
カメラとライトは名前の一致だけを見る（撮影用で、ゲームには入らない）。
"""
import argparse
import json
import sys

import bpy
import numpy as np

SKIP_TYPES = {"CAMERA", "LIGHT"}


def _args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--old", required=True)
    ap.add_argument("--new", required=True)
    ap.add_argument("--scale", type=float, required=True)
    ap.add_argument("--tol", type=float, default=1e-4, help="位置の許容差（m）")
    ap.add_argument("--json", help="結果の書き出し先")
    return ap.parse_args(argv)


def _snapshot(path):
    bpy.ops.wm.open_mainfile(filepath=path)
    dg = bpy.context.evaluated_depsgraph_get()
    snap = {}
    for ob in bpy.data.objects:
        mw = np.array(ob.matrix_world, dtype=np.float64)
        rec = {
            "type": ob.type,
            "parent": ob.parent.name if ob.parent else None,
            "parent_type": ob.parent_type if ob.parent else None,
            "parent_bone": ob.parent_bone or None,
            "basis": mw[:3, :3].copy(),
            "loc": mw[:3, 3].copy(),
        }
        if ob.type == "MESH":
            ev = ob.evaluated_get(dg)
            me = ev.to_mesh()
            try:
                n = len(me.vertices)
                co = np.empty(n * 3, dtype=np.float64)
                me.vertices.foreach_get("co", co)
                co = co.reshape(n, 3) @ mw[:3, :3].T + mw[:3, 3]
                me.calc_loop_triangles()
                rec.update(verts=co, polys=len(me.polygons), tris=len(me.loop_triangles))
            finally:
                ev.to_mesh_clear()
            data = ob.data
            uvs = {}
            for layer in data.uv_layers:
                a = np.empty(len(layer.data) * 2, dtype=np.float64)
                layer.data.foreach_get("uv", a)
                uvs[layer.name] = a
            rec["uvs"] = uvs
            rec["materials"] = [s.material.name if s.material else None for s in ob.material_slots]
        snap[ob.name] = rec
    return snap


def compare(old, new, s, tol):
    fails, info = [], {"objects": len(old), "meshes": 0, "max_vertex_error_m": 0.0}
    missing = sorted(set(old) - set(new))
    extra = sorted(set(new) - set(old))
    if missing:
        fails.append({"what": "新しい方に無いオブジェクト", "names": missing})
    if extra:
        fails.append({"what": "新しい方で増えたオブジェクト", "names": extra})
    worst = 0.0
    for name in sorted(set(old) & set(new)):
        a, b = old[name], new[name]
        if a["type"] in SKIP_TYPES and b["type"] == a["type"]:
            continue
        for key in ("type", "parent", "parent_type", "parent_bone"):
            if a[key] != b[key]:
                fails.append({"what": f"{key} が違う", "name": name, "old": a[key], "new": b[key]})
        if not np.allclose(a["basis"], b["basis"], atol=1e-5):
            fails.append({"what": "回転・拡大（世界行列の 3×3）が違う", "name": name,
                          "old": a["basis"].round(5).tolist(), "new": b["basis"].round(5).tolist()})
        d = float(np.abs(b["loc"] - s * a["loc"]).max())
        if d > tol:
            fails.append({"what": "位置が 旧×倍率 でない", "name": name, "error_m": d,
                          "old": a["loc"].round(5).tolist(), "new": b["loc"].round(5).tolist()})
        if a["type"] != "MESH" or b["type"] != "MESH":
            continue
        info["meshes"] += 1
        for key in ("polys", "tris"):
            if a[key] != b[key]:
                fails.append({"what": f"{key} の数が違う", "name": name, "old": a[key], "new": b[key]})
        if a["verts"].shape != b["verts"].shape:
            fails.append({"what": "頂点数が違う", "name": name,
                          "old": len(a["verts"]), "new": len(b["verts"])})
        else:
            err = float(np.abs(b["verts"] - s * a["verts"]).max()) if len(a["verts"]) else 0.0
            worst = max(worst, err)
            if err > tol:
                fails.append({"what": "頂点が 旧×倍率 でない", "name": name, "error_m": err})
        if a["materials"] != b["materials"]:
            fails.append({"what": "マテリアルが違う", "name": name,
                          "old": a["materials"], "new": b["materials"]})
        if sorted(a["uvs"]) != sorted(b["uvs"]):
            fails.append({"what": "UV の層が違う", "name": name,
                          "old": sorted(a["uvs"]), "new": sorted(b["uvs"])})
        else:
            for layer, uv in a["uvs"].items():
                other = b["uvs"][layer]
                if uv.shape != other.shape or (len(uv) and float(np.abs(uv - other).max()) > 1e-6):
                    fails.append({"what": "UV の値が違う", "name": name, "layer": layer})
    info["max_vertex_error_m"] = worst
    return fails, info


def main():
    args = _args()
    old = _snapshot(args.old)
    new = _snapshot(args.new)
    fails, info = compare(old, new, args.scale, args.tol)
    result = {"scale": args.scale, "tol_m": args.tol, **info, "failures": fails}
    text = json.dumps(result, ensure_ascii=False, indent=1, default=str)
    if args.json:
        with open(args.json, "w") as f:
            f.write(text + "\n")
    print(f"check_scaled: オブジェクト {info['objects']}・メッシュ {info['meshes']}・"
          f"頂点の最大誤差 {info['max_vertex_error_m']*1000:.4f} mm・不合格 {len(fails)} 件")
    for f in fails[:40]:
        print("  ", json.dumps(f, ensure_ascii=False, default=str)[:300])
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
