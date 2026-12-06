"""車体の折れ帯から選択画面用の紋章と色見本を描く。Python 3 + Pillow。"""
from pathlib import Path

from PIL import Image, ImageDraw


OUT = Path(__file__).resolve().parents[1]
RED = "#DE393C"
ORANGE = "#F18D04"
YELLOW = "#FCB32E"
WHITE = "#FFFFFF"
SAMPLES = 16


def artwork(size, mode, background, shapes):
    canvas = Image.new(mode, (size * SAMPLES, size * SAMPLES), background)
    draw = ImageDraw.Draw(canvas)
    for color, points in shapes:
        draw.polygon([(x * SAMPLES, y * SAMPLES) for x, y in points], fill=color)
    # 面積平均。透明な縁にも塗りの色を保ち、縮小時に黒い縁が出るのを防ぐ。
    return canvas.resize((size, size), Image.Resampling.BOX)


def main():
    # 上の面は細長く、折り返した下の面は短く。先端は垂直に切り落とす。
    crest = artwork(128, "RGBA", (0, 0, 0, 0), [
        (RED, [(9, 61), (84, 13), (119, 13), (98, 39), (59, 64),
               (108, 92), (86, 117), (9, 74)]),
        (YELLOW, [(16, 63), (87, 18), (108, 18), (96, 32), (46, 64)]),
        (ORANGE, [(16, 69), (47, 67), (100, 96), (86, 111)]),
        (WHITE, [(16, 63), (46, 64), (61, 75), (16, 69)]),
    ])
    crest.save(OUT / "badge.png")
    crest.save(OUT / "logo.png")

    # 車体側面の模様を切り取ったような見本。帯の両端を枠外へ延ばす。
    swatch = artwork(64, "RGB", WHITE, [
        (RED, [(50, -4), (88, -4), (46, 29), (89, 58), (63, 73), (-7, 33)]),
        (ORANGE, [(61, -4), (83, -4), (38, 29), (83, 59), (70, 67), (3, 32)]),
        (YELLOW, [(69, -4), (83, -4), (38, 29), (83, 59), (75, 62), (17, 31)]),
    ])
    swatch.save(OUT / "livery.png")


if __name__ == "__main__":
    main()
