"""参照画のカメラを、車体に固定した実寸の対応点にフィットさせる。"""
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np


W, H = 1536, 1024
# 画素原点は左上。左右はすべて車両の左右。ホイールの外蓋と接地点を区別する。
# 横からのハブの2点は既存の測定資料の重心。ほかは各原画を見て読んだ。
PIXELS = {
    "front34_left": {
        "hub_LF": (970,725), "hub_LR": (1421,562),
        "contact_LF": (927,956), "contact_RF": (229,842), "contact_LR": (1382,740),
        "head_L": (789,449), "head_R": (455,418),
        "wing_peak_L": (1348,49), "wing_peak_R": (874,46),
        "wing_nose_L": (1116,250), "scoop_top": (868,183),
        "scoop_base": (820,257), "glass_base": (658,400),
        "side_glass_back_L": (1042,417), "side_sill_aft_L": (1290,586),
    },
    "side_left": {
        "hub_LF": (402.2,693.3), "hub_LR": (1289.4,645.4),
        "contact_LF": (402,850), "contact_LR": (1289,829),
        "head_L": (389,460), "wing_peak_L": (1370,110), "wing_nose_L": (960,309),
        "side_glass_front_L": (565,460), "side_glass_back_L": (869,463),
        "side_sill_aft_L": (1091,650), "scoop_base": (704,312),
    },
    "front": {
        "contact_LF": (1179,930), "contact_RF": (353,930),
        "top_LF": (1178,502), "top_RF": (355,502),
        "head_L": (1000,452), "head_R": (528,451),
        "wing_peak_L": (1029,73), "wing_peak_R": (512,73),
        "scoop_top": (768,207), "scoop_base": (768,284), "glass_base": (768,437),
    },
    "rear": {
        "contact_LR": (311,955), "contact_RR": (1220,955),
        "top_LR": (310,435), "top_RR": (1221,435),
        "wing_peak_L": (418,29), "wing_peak_R": (1116,29),
        "tail_L": (524,494), "tail_R": (1015,494), "exhaust_exit": (555,414),
    },
}
# 車両が占める矩形。影や砂利を含めず、バンパー・タイヤ・翼端板の外縁を読む。
OUTLINES = {
    "front34_left": (26,44,1502,960), "side_left": (53,108,1486,851),
    "front": (276,69,1257,933), "rear": (209,26,1329,957),
}
TITLES = {"front34_left":"左斜め前", "side_left":"左側面", "front":"正面", "rear":"後面"}
LABELS = {
    "head":"ヘッドライトのレンズ中心", "contact":"タイヤ接地部の中央",
    "top":"タイヤ頂部の中央", "hub":"ホイールの外側ハブ中心",
    "wing_peak":"翼端板の頂点", "wing_nose":"翼端板の前端",
    "tail":"赤尾灯の中心", "side_glass_front":"側面キャノピー下辺の前角",
    "side_glass_back":"側面キャノピー下辺の後角", "side_sill_aft":"塗装した側面の後端下角",
    "scoop_top":"スクープ吸気口上縁中央", "scoop_base":"スクープ台座の前縁中央",
    "glass_base":"前面キャノピー下枠中央", "exhaust_exit":"排気口の中心",
}
POSITIONS = {"L":"左", "R":"右", "LF":"左前", "RF":"右前", "LR":"左後", "RR":"右後"}

# 方位角・仰角・レンズの探索範囲。正面・背面で左右の誤差を車体のヨー角に転嫁しない。
VIEWS = {
    "front34_left": ((22,59),(5,25), (36,115), (37,12,62,565)),
    "side_left": ((71,103),(-1,15), (45,160), (83,5,88,490)),
    "front": ((-1.5,1.5),(0,16), (35,145), (0,6,70,605)),
    "rear": ((178.5,181.5),(-1,14), (35,145), (180,5,70,650)),
}


def label(key):
    if key in LABELS:
        return LABELS[key]
    part, position = key.rsplit("_",1)
    return LABELS[part] + "（" + POSITIONS[position] + "）"


def frame(params):
    """画面の縦横ピクセルは正方形で主点は画像中央。幅36 mmのセンサー。"""
    az, el, roll = np.radians(params[:3])
    focal_mm, scale, dx, dy = params[3:]
    back = np.array([-np.sin(az)*np.cos(el), np.cos(az)*np.cos(el), np.sin(el)])
    horizontal = np.array([-np.cos(az), -np.sin(az), 0.])
    vertical = np.cross(back, horizontal)
    right = np.cos(roll)*horizontal + np.sin(roll)*vertical
    up = -np.sin(roll)*horizontal + np.cos(roll)*vertical
    axes = np.array([right, up, back])
    focal_px = focal_mm * W / 36.
    pos = np.array([0.,0.,.66]) + right*dx + up*dy + back*(focal_px/scale)
    return pos, axes, focal_px


def project(params, points):
    pos, axes, focal_px = frame(params)
    view = (points-pos) @ axes.T
    return np.stack((W/2 - focal_px*view[:,0]/view[:,2],
                     H/2 + focal_px*view[:,1]/view[:,2]),axis=1)


def bounds(xy):
    return np.r_[xy.min(axis=0), xy.max(axis=0)]


def fit_all(landmarks):
    from scipy.optimize import least_squares

    hull = np.asarray(landmarks.get("_silhouette", []))
    data = {}
    for name, readings in PIXELS.items():
        keys = [key for key in readings if key in landmarks]
        if len(keys)<6:
            raise ValueError(f"{name} の実形状との対応は {len(keys)} 点。6点以上必要。")
        xyz = np.array([landmarks[k] for k in keys],dtype=float)
        measured = np.array([readings[k] for k in keys])
        yaw, pitch, lenses, initial = VIEWS[name]
        az, el, lens, scale = initial
        lower = [yaw[0],pitch[0],-2.5,lenses[0],280,-.7,-.5]
        upper = [yaw[1],pitch[1],2.5,lenses[1],1050,.7,.5]
        def residual(params):
            point_errors = (project(params,xyz)-measured).ravel()
            if not len(hull):
                return point_errors
            box = bounds(project(params,hull))
            # 物理点の誤差を残したまま、画像における車両の大きさとフレーミングも合わせる。
            edge_errors = 2.0 * (box - np.asarray(OUTLINES[name]))
            margins = np.r_[box[:2] - 9, np.asarray([W-9,H-9]) - box[2:]]
            visibility = []
            if name == "rear":
                # 背面画では遠い前輪の頂部は近い後輪の外形から上に突出していない。
                # 左右を同時に制約し、灯火の残差だけで俯角が深くなる解を除く。
                distant_tops=project(params,np.array([[-.64,.875,.630],[.64,.875,.630]]))
                near_tops=project(params,np.array([[-.64,-.875,.710],[.64,-.875,.710]]))
                visibility=5*np.minimum(distant_tops[:,1]-near_tops[:,1],0)
            return np.r_[point_errors, edge_errors, 20 * np.minimum(margins,0), visibility]
        solve = least_squares(residual,[az,el,0,lens,scale,0,0],bounds=(lower,upper),
                              x_scale="jac",loss="soft_l1",f_scale=18,max_nfev=450)
        pos,axes,_ = frame(solve.x)
        data[name]={"params":solve.x.tolist(),"pos":pos.tolist(),"axes":axes.tolist(),
                    "keys":keys,"xyz":xyz.tolist(),"read":measured.tolist(),
                    "projected":project(solve.x,xyz).tolist()}
        if len(hull):
            data[name]["box"] = bounds(project(solve.x,hull)).tolist()
    return data


def exterior_support():
    """球状に分布した各方向の、実メッシュ表面で最も外側の点を集める。"""
    import bpy
    root=bpy.data.objects.get("ROOT")
    if root is None:
        return []
    points=[]
    graph=bpy.context.evaluated_depsgraph_get()
    for child in root.children_recursive:
        if child.type!="MESH" or child.hide_render or not len(child.data.vertices):
            continue
        obj=child.evaluated_get(graph)
        mesh=obj.to_mesh()
        matrix=np.array(obj.matrix_world)
        coords=np.empty(len(mesh.vertices)*3,dtype=np.float32)
        mesh.vertices.foreach_get("co",coords)
        points.append(coords.reshape((-1,3)) @ matrix[:3,:3].T + matrix[:3,3])
        obj.to_mesh_clear()
    if not points:
        return []
    cloud=np.concatenate(points)
    support=set()
    for phi in np.radians(np.arange(-90,91,7.5)):
        theta=np.radians(np.arange(0,360,7.5))
        directions=np.column_stack((np.cos(phi)*np.cos(theta),np.cos(phi)*np.sin(theta),
                                    np.full_like(theta,np.sin(phi))))
        for chunk in np.array_split(directions,6):
            support.update(np.argmax(cloud @ chunk.T,axis=0).tolist())
    return cloud[sorted(support)].tolist()


def external_python():
    # Blender 同梱の numpy と、別の Python の拡張モジュールは混ぜない。
    for entry in [os.environ.get("EXTERIOR_PYTHON"), "/usr/bin/python3",
                  shutil.which("python3"), str(Path.home()/"miniforge3/bin/python3")]:
        if entry and Path(entry).is_file():
            result = subprocess.run([entry,"-B","-c","import scipy.optimize, PIL.Image, numpy"],
                                    capture_output=True)
            if result.returncode==0:
                return entry
    raise RuntimeError("画像の実測と合成に scipy、Pillow、numpy が入った Python 3 が必要です。EXTERIOR_PYTHON で指定できます。")


def measurement_report(out, results):
    lines=["# カメラと参照画の対応点","","画像の左上を (0, 0) とし、横 1,536 × 縦 1,024 画素の原寸で測った。"
           "側面のハブは `docs/research/measurements.md` の重心を使った。ほかの参照点は目視で読み取った。"
           "モデルの車輪の接地点・頂点は指定車軸の直下・直上のトレッド中心で代表させた。"
           "実際の参照画ではノブの頂きや陰、接地部の厚みで読み取り位置に幅がある。","",
           "依頼01bでは依頼01の納品モデルから読み取ったカメラ行列と焦点距離を固定し、各点を再投影した。依頼04ではカメラと対応点を車体と同じ倍率で原点から移し、向きと画角を保持した。依頼01での設定方法は以下のとおり。センサー幅は 36 mm、主点は画面中央。対応点の水平・垂直位置について、外れ値の影響を抑える最小二乗法で"
           "カメラの位置・回転・焦点距離を合わせた。残差は各点の二次元ユークリッド距離。"
           "画像やモデルの縦横比を変える補正はしていない。車両が画像に占める範囲も合わせるため、実メッシュの外側の支持点を投影し、"
           "左右上下の外縁を合わせて最適化した。支持点は世界座標で方位・仰角とも 7.5° 間隔で抽出した。"
           "後面では、手前の後輪より上に前輪が現れないという画像の見え方も制約に加えた。","",
           "| 視点 | 対応点数 | 平均誤差 (px) | 二乗平均平方根 (px) | 最大誤差 (px) |",
           "|---|---:|---:|---:|---:|"]
    details=[]
    for name,v in results.items():
        rendered,read = np.array(v["projected"]),np.array(v["read"])
        errors=np.linalg.norm(rendered-read,axis=1)
        lines.append(f"| {TITLES[name]} | {len(errors)} | {errors.mean():.1f} | {np.sqrt(np.mean(errors**2)):.1f} | {errors.max():.1f} |")
        pos=", ".join(f"{i:.4f}" for i in v["pos"])
        az,el,roll,lens=v["params"][:4]
        details += ["",f"## {TITLES[name]}","",
                    f"世界座標 ({pos}) m、方位角 {az:.2f}°、仰角 {el:.2f}°、ロール {roll:.2f}°、焦点距離 {lens:.2f} mm。"
                    "方位角は車両正面が 0°、車両左が 90°。","",
                    "| 部品と対応点 | モデル世界座標 (m) | 参照画像 (px) | モデル投影 (px) | 誤差 (px) |",
                    "|---|---|---|---|---:|"]
        if "box" in v:
            ref=", ".join(str(i) for i in OUTLINES[name])
            actual=", ".join(f"{i:.1f}" for i in v["box"])
            details[-2:-2]=[f"車両の外接枠（左・上・右・下、px）は参照 ({ref})、モデル ({actual})。",""]
        for k,world,r,p,e in zip(v["keys"], v["xyz"],read,rendered,errors):
            details.append(f"| {label(k)} | ({', '.join(f'{i:.3f}' for i in world)}) | ({r[0]:.1f}, {r[1]:.1f}) | ({p[0]:.1f}, {p[1]:.1f}) | {e:.1f} |")
    target=out/"compare"/"camera.md"
    target.parent.mkdir(parents=True,exist_ok=True)
    target.write_text("\n".join(lines+details)+"\n",encoding="utf-8")


def setup(scene, out, landmarks, scale):
    import bpy
    from bpy_extras.object_utils import world_to_camera_view
    from mathutils import Matrix,Vector
    out=Path(out)
    pts={k:list(map(float, v)) for k,v in landmarks.items()}
    for axle,y,rad in [("F",.875,.315),("R",-.875,.355)]:
        for side,x in [("L",-.64),("R",.64)]:
            pts["contact_"+side+axle]=[x,y,0.]
            pts["top_"+side+axle]=[x,y,2*rad]
    pts = {key: [v * scale for v in coords] for key, coords in pts.items()}
    pts["_silhouette"] = exterior_support()
    presets=json.loads(Path(__file__).with_name("cameras_01.json").read_text())
    solved={}
    collection=bpy.data.collections.new("Reference cameras")
    scene.collection.children.link(collection)
    scene.render.resolution_x=W
    scene.render.resolution_y=H
    scene.render.resolution_percentage=100
    scene.render.pixel_aspect_x=1
    scene.render.pixel_aspect_y=1
    cameras={}
    for name, readings in PIXELS.items():
        preset=presets[name]
        lens=bpy.data.cameras.new("Optics_"+name)
        lens.lens=preset["lens"]
        lens.sensor_width=36
        lens.sensor_fit="HORIZONTAL"
        lens.clip_start=.05
        obj=bpy.data.objects.new("Camera_"+name,lens)
        collection.objects.link(obj)
        obj.matrix_world=Matrix(preset["matrix"])
        obj.location *= scale
        bpy.context.view_layer.update()
        keys=list(readings)
        xyz=[pts[k] for k in keys]
        def pixels(points):
            ndc=[world_to_camera_view(scene,obj,Vector(p)) for p in points]
            return np.array([(p.x*W,(1-p.y)*H) for p in ndc])
        axes=obj.matrix_world.to_3x3()
        back=axes.col[2]
        az=math.degrees(math.atan2(-back.x,back.y))
        el=math.degrees(math.asin(back.z))
        roll=math.degrees(math.atan2(axes.col[0].z,axes.col[1].z))
        solved[name]=dict(keys=keys,xyz=xyz,read=[readings[k] for k in keys],
                          projected=pixels(xyz),box=bounds(pixels(pts["_silhouette"])),
                          params=(az,el,roll,lens.lens),pos=list(obj.matrix_world.translation))
        cameras[name]=obj
    measurement_report(out,solved)
    return cameras


def surface_tree():
    import bpy
    from mathutils.bvhtree import BVHTree
    vertices, faces=[],[]
    graph=bpy.context.evaluated_depsgraph_get()
    for obj in bpy.data.objects["ROOT"].children_recursive:
        if obj.type!="MESH" or obj.hide_render:
            continue
        evaluated=obj.evaluated_get(graph)
        mesh=evaluated.to_mesh()
        start=len(vertices)
        matrix=evaluated.matrix_world
        vertices.extend(matrix@v.co for v in mesh.vertices)
        mesh.calc_loop_triangles()
        faces.extend([start+i for i in tri.vertices] for tri in mesh.loop_triangles)
        evaluated.to_mesh_clear()
    return BVHTree.FromPolygons(vertices,faces,all_triangles=True)


def depth_and_normal(tree, camera, scale):
    # 車両メッシュだけに光線を当てる。背景や床は色・アルファを問わない。
    nx,ny=W,H
    focal=nx*camera.data.lens/camera.data.sensor_width
    axes=camera.matrix_world.to_3x3()
    rx,up,back=(axes.col[k].copy() for k in range(3))
    origin=camera.matrix_world.translation
    depth=np.full((ny,nx),np.nan,dtype=np.float32)
    normal=np.zeros((ny,nx,3),dtype=np.float32)
    dx=rx/focal
    for j in range(ny):
        row=-back+dx*(.5-nx/2)+up*((ny/2-j-.5)/focal)
        for i in range(nx):
            _hit,nrm,_face,dist=tree.ray_cast(origin,row)
            if dist is not None:
                depth[j,i]=dist
                normal[j,i]=nrm
            row+=dx
    occupancy=np.where(np.isfinite(depth),255,0).astype("uint8")
    # 外縁は原寸で残す。内部の折れや奥行きの段差は半寸で読みやすく抽出する。
    depth=depth[::2,::2]
    normal=normal[::2,::2,:]
    ny,nx=depth.shape
    edge=np.zeros((ny,nx),dtype=np.uint8)
    for axis in (0,1):
        neighbour=np.roll(depth,1,axis)
        normals=np.roll(normal,1,axis)
        different=(np.abs(neighbour-depth)>.055*scale)|(np.sum(normals*normal,axis=2)<.30)
        edge[np.isfinite(depth)&np.isfinite(neighbour)&different]=255
    return edge,occupancy


def compare(out, scale):
    import bpy
    out=Path(out)
    tree=surface_tree()
    py=external_python()
    for name in PIXELS:
        edge,occupancy=depth_and_normal(tree,bpy.data.objects["Camera_"+name], scale)
        subprocess.run([py,"-B",str(Path(__file__).resolve()),"compare",str(out),name],
                       input=edge.tobytes()+occupancy.tobytes(),check=True)


def compose(out, name, raw):
    from PIL import Image,ImageDraw,ImageFont,ImageFilter
    base=Image.open(out.parents[1]/"refs"/"concept"/(name+".png")).convert("RGB")
    render=Image.open(out/("render_"+name+".png")).convert("RGBA")
    if base.size!=(W,H) or render.size!=(W,H):
        raise ValueError("比較には1536×1024の原寸レンダーが必要です。")
    alpha=render.getchannel("A")
    # 暗いタイヤも乳白色の翼も見分けやすい薄いグレーを双方比較のモデル背景に使う。
    matte=Image.new("RGB",(W,H),(192,198,201))
    matte.paste(render,(0,0),alpha)
    sheet=Image.new("RGB",(W*2,H+48),(31,38,42))
    sheet.paste(base,(0,48));sheet.paste(matte,(W,48))
    jp=Path("/System/Library/Fonts/ヒラギノ角ゴシック W3.ttc")
    font=ImageFont.truetype(str(jp),23) if jp.exists() else ImageFont.load_default()
    draw=ImageDraw.Draw(sheet)
    if jp.exists():
        headings=["完成イメージ","外装モデル"]
    else:
        headings=["Reference","Exterior model"]
    for x,title in zip((20,W+20),headings):
        draw.text((x,9),title+("   /   "+TITLES[name] if jp.exists() else ""),font=font,fill=(240,244,246))
    target=out/"compare"
    target.mkdir(exist_ok=True)
    sheet = sheet.resize((1600, round(sheet.height * 1600 / sheet.width)), Image.Resampling.LANCZOS)
    sheet.save(target/(name+"_side_by_side.png"),compress_level=5)
    split=W*H//4
    mask=Image.frombytes("L",(W,H),raw[split:])
    outer=np.array(mask.filter(ImageFilter.MaxFilter(5)),dtype=int)-np.array(mask.filter(ImageFilter.MinFilter(3)),dtype=int)
    edge=Image.frombytes("L",(W//2,H//2),raw[:split]).resize((W,H),Image.Resampling.BILINEAR)
    # 接地面・タイヤの外縁も原寸のレイ判定から取り、影を混ぜない。
    result=Image.blend(base,Image.new("RGB",base.size,(44,53,60)),.18)
    result.paste((127,241,228),mask=edge.point(lambda x:int(.80*x)))
    halo=Image.fromarray(outer.astype("uint8")).filter(ImageFilter.MaxFilter(3))
    result.paste((16,61,66),mask=halo.point(lambda i:int(.65*i)))
    result.paste((53,255,219),mask=Image.fromarray(outer.astype("uint8")))
    result.save(target/(name+"_edges.png"),compress_level=5)


if __name__=="__main__":
    if sys.argv[1]=="fit":
        print(json.dumps(fit_all(json.load(sys.stdin))))
    elif sys.argv[1]=="compare":
        compose(Path(sys.argv[2]),sys.argv[3],sys.stdin.buffer.read())
