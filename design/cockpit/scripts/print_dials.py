"""Typeset the four instrument scales onto a single original albedo atlas."""
from io import BytesIO
import math
from pathlib import Path
import sys

from PIL import Image, ImageDraw, ImageFont


CELL = 640
SCALE = 2
FONTS = Path(__file__).resolve().with_name('fonts')
IVORY = (245, 240, 224)
RED = (232, 68, 52)


# 04b の文字盤原版（各計器 1280 × 1280）での印字枠。左・上・幅・高さを
# 字形から独立させ、書体のサイドベアリングや数字幅で目盛りとの位置を変えない。
NARROW_LABELS = {
    'OIL': [('0', 232, 603, 40, 73), ('200', 299, 329, 133, 73),
            ('400', 572, 216, 134, 73), ('600', 847, 329, 132, 73),
            ('800', 961, 603, 132, 73), ('kPa', 576, 990, 130, 68)],
    'RPM': [('×1000 r/min', 457, 929, 364, 61)],
    'TEMP': [('40', 207, 603, 88, 73), ('60', 323, 329, 86, 73),
             ('80', 597, 216, 86, 73), ('100', 850, 329, 129, 73),
             ('120', 964, 603, 129, 73), ('°C', 596, 989, 87, 69)],
    'FUEL': [('E', 231, 604, 46, 72), ('½', 608, 215, 64, 75),
             ('F', 1007, 604, 41, 72)],
}
MAIN_LABELS = {
    'OIL': [('OIL', 548, 833, 187, 100)],
    'RPM': [('0', 303, 876, 50, 88), ('1', 218, 709, 25, 86),
            ('2', 202, 517, 50, 87), ('3', 278, 342, 52, 88),
            ('4', 425, 221, 56, 86), ('5', 615, 177, 50, 87),
            ('6', 801, 220, 51, 89), ('7', 950, 343, 50, 86),
            ('8', 1024, 517, 54, 88), ('9', 1017, 709, 50, 87),
            ('10', 904, 876, 101, 88)],
    'TEMP': [('TEMP', 473, 834, 330, 98)],
    'FUEL': [('FUEL', 492, 833, 302, 99)],
}


def print_labels(canvas, labels, font_name):
    font = ImageFont.truetype(str(FONTS / font_name), 256)
    scale = canvas.width / 1280
    for content, x, y, width, height in labels:
        bounds = tuple(round(v * scale) for v in (x, y, x + width, y + height))
        size = (bounds[2] - bounds[0], bounds[3] - bounds[1])
        left, top, right, bottom = font.getbbox(content)
        mask = Image.new('L', (right - left, bottom - top))
        ImageDraw.Draw(mask).text((-left, -top), content, fill=255, font=font)
        ink = mask.crop(mask.getbbox()).resize(size, Image.Resampling.LANCZOS)
        canvas.paste(IVORY, bounds, ink)


def dial(kind):
    size = CELL * SCALE
    canvas = Image.new('RGB', (size, size), (31, 34, 38))
    draw = ImageDraw.Draw(canvas)
    cx = cy = size / 2
    radius = size * .5

    def at(angle, distance):
        a = math.radians(angle)
        return (cx + math.sin(a) * distance * radius,
                cy - math.cos(a) * distance * radius)

    def arc(angle1, angle2, distance, color, weight):
        coords = [at(angle1 + (angle2 - angle1) * i / 128, distance)
                  for i in range(129)]
        draw.line(coords, fill=color, width=max(1, round(weight * radius)))

    tach = kind == 'RPM'
    start, end = (-132, 132) if tach else (-90, 90)
    total = 50 if tach else 24
    major = 5 if tach else 6
    arc(start, end, .944, (114, 117, 114), .006)
    if tach:
        arc(start + (end - start) * .8, end, .915, RED, .063)
    for i in range(total + 1):
        a = start + (end - start) * i / total
        long = i % major == 0
        mid = not long and not tach and i % 3 == 0
        ink = IVORY
        r1 = (.784 if tach else .75) if long else (.82 if mid else .855)
        draw.line((at(a, r1), at(a, .942)), fill=ink,
                  width=round(radius * (.017 if long else .009)))
    print_labels(canvas, NARROW_LABELS[kind], 'BarlowCondensed-SemiBold.ttf')
    print_labels(canvas, MAIN_LABELS[kind], 'BarlowSemiCondensed-Medium.ttf')
    return canvas.resize((CELL, CELL), Image.Resampling.LANCZOS)


def main():
    atlas = Image.new('RGB', (2 * CELL, 2 * CELL))
    for i, name in enumerate(('OIL', 'RPM', 'TEMP', 'FUEL')):
        atlas.paste(dial(name), (i % 2 * CELL, i // 2 * CELL))
    dst = BytesIO()
    atlas.save(dst, format='PNG')
    sys.stdout.buffer.write(dst.getvalue())


if __name__ == '__main__':
    main()
