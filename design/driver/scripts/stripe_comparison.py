"""同じ立位画像の袖・脚を原寸で切り出し、2種類の帯と三面図を比較する。"""
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

DRIVER=Path(__file__).resolve().parents[1]


def compare():
    width,height=144,112
    label_width,gutter=132,12
    sheet=Image.new('RGB',(label_width+3*(2*width+gutter)+12,64+3*(height+8)),'#f4f4f1')
    draw=ImageDraw.Draw(sheet)
    font_file=next(Path('/System/Library/Fonts').glob('*角* W4.ttc'))
    font=ImageFont.truetype(str(font_file),18)
    small=ImageFont.truetype(str(font_file),14)
    rows=(('turnaround','三面図'),('renders','前後からの幅'),
          ('variants/side_width/renders','側面の主帯幅'))
    for i,(folder,label) in enumerate(rows):
        top=64+i*(height+8)
        draw.text((12,top+height/2-10),label,font=font,fill='#222625')
        for j,(view,name) in enumerate((('front','正面'),('side','左側面'),('back','背面'))):
            x=label_width+j*(2*width+gutter)
            if i==0: draw.text((x,6),name,font=font,fill='#222625')
            with Image.open(DRIVER/folder/(view+'.png')) as source:
                picture=source.convert('RGB')
                for k,(y,part) in enumerate(((420,'袖'),(950,'脚'))):
                    if i==0: draw.text((x+k*width,36),part,font=small,fill='#51565a')
                    # Only centre the crop horizontally. Keep the scale and orientation.
                    r,g,b=np.array(picture)[y].astype(int).T
                    coloured=(r-b>42)&(r>g*1.02)&(r>105)
                    if view!='side': coloured[490:]=False
                    indices=np.flatnonzero(coloured)
                    span=np.split(indices,np.flatnonzero(np.diff(indices)>6)+1)[0]
                    cx=int((span[0]+span[-1])/2)
                    box=(cx-width//2,y-height//2,cx+width//2,y+height//2)
                    sheet.paste(picture.crop(box),(x+k*width,top))
    sheet.save(DRIVER/'variants/stripe_comparison.png')


if __name__=='__main__':
    compare()
