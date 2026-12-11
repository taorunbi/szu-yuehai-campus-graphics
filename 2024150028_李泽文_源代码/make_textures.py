"""Generate the program's TGA materials and campus wayfinding text with Pillow."""
from pathlib import Path
import math
import os
import random

from PIL import Image, ImageDraw, ImageFont

ASSETS = Path(__file__).resolve().parent / "assets"
ASSETS.mkdir(exist_ok=True)
FONTS = Path(os.environ.get("WINDIR", r"C:\Windows")) / "Fonts"
TAU = 2*math.pi


def save(image, name):
    image.convert("RGB").save(ASSETS / f"{name}.tga", compression="raw")


def change(color, value):
    return tuple(round(max(0, min(255, c+value))) for c in color)


def noise(x, y):
    return (math.sin(TAU*(x*2+y*3))*.52+math.cos(TAU*(x*7-y*6))*.31
            +math.sin(TAU*(x*17+y*11))*.17)


def grass(x,y,rng):
    return change((152,165,134),noise(x,y)*10+rng.uniform(-7,7))


def stone(x,y,rng):
    return change((219,216,203),noise(x,y)*10+math.sin(TAU*(y*9+noise(x,y)*.2))*2
                  +rng.uniform(-5,5))


def concrete(x,y,rng):
    pores=rng.randrange(110)==0
    return change((230,232,226),noise(x,y)*5+rng.uniform(-4,3) -(9 if pores else 0))


def asphalt(x,y,rng):
    aggregate=(rng.randrange(4)==0)
    return change((190,193,189), noise(x,y)*2+rng.uniform(-6,5)+(8 if aggregate else -2))


def paving(x,y,rng):
    r=int(y*8)
    col=(x*6+(r%2)*.5)%6
    joint=min(col%1,(y*8)%1)
    if joint<.017:
        return change((155,151,139),rng.uniform(-3,3))
    return change((218,214,199),(r*11+int(col)*13)%16-8+noise(x,y)*6+rng.uniform(-3,3))


def glass(x,y,rng):
    cx,cy=x*4,y*4
    c,r=int(cx),int(cy)
    fx,fy=cx%1,cy%1
    if fx<.026 or fy<.021:
        return (174,180,173)
    lit=((c*5+r*11)%13)/12
    shade=-(18 if fy>.79 and (c+r)%3==0 else 0)
    soft=math.sin((fx+fy*.55)*math.pi)*7
    return change((67,91,98),shade+lit*28+soft+noise(x,y)*3+rng.uniform(-1,1))


def tile(name, pattern):
    n=384
    rng=random.Random(1818)
    image=Image.new("RGB",(n,n))
    image.putdata([pattern(x/n,y/n,rng) for y in range(n) for x in range(n)])
    save(image,name)


def sign(asset,label,en):
    image=Image.new("RGB",(900,152),(75,44,53))
    draw=ImageDraw.Draw(image)
    draw.rectangle((0,0,16,152),fill=(202,158,101))
    draw.line((41,101,845,101),fill=(170,140,124),width=1)
    draw.text((43,49),label,font=ImageFont.truetype(str(FONTS/"msyh.ttc"),67),
              fill=(250,243,218),anchor="lm")
    draw.text((47,123),en,font=ImageFont.truetype(str(FONTS/"segoeui.ttf"),24),
              fill=(227,202,179),anchor="lm")
    save(image,asset)


if __name__=="__main__":
    for name,pattern in (("grass",grass),("stone",stone),("plaza",paving),
                         ("concrete",concrete),("glass",glass),("asphalt",asphalt)):
        tile(name,pattern)
    sign("north","汇典楼","NORTH LIBRARY")
    sign("south","汇智楼","SOUTH LIBRARY")
    sign("art","致艺楼","ARTS AND DESIGN")
    sign("science","致理楼","SCIENCE AND ENGINEERING")
    sign("bridge","召南桥","ZHAONAN BRIDGE")
    sign("sangtian","桑田广场","SANGTIAN SQUARE")
    for roman, chinese in (
        ("lide","立德门"),("ligong","立功门"),("liye","立业门"),("liyan","立言门"),
        ("lizhi","立志门"),("lixin","立心门"),("zhiyuan","致远门"),("zhixin","致新门"),
        ("zhicheng","致诚门"),("zhiheng","致恒门"),("zhihe","致和门"),
    ):
        sign(f"gate-{roman}",chinese,roman.upper()+" GATE")
    for asset,chinese,roman in (
        ("soft-hall","至柔馆","ZHIROU SPORTS HALL"),
        ("hospital","校医院","CAMPUS CLINIC"),
        ("new-bridge","周南桥","ZHOUNAN BRIDGE"),
        ("dorm-spring","春笛","CHUNDI"),("dorm-summer","夏筝","XIAZHENG"),
        ("dorm-autumn","秋瑟","QIUSE"),("dorm-winter","冬筑","DONGZHU"),
        ("science-l1","致理楼 L1","ZHILI BUILDING L1"),("science-l2","致理楼 L2","ZHILI BUILDING L2"),
        ("science-l3","致理楼 L3","ZHILI BUILDING L3"),("zhiteng","致腾楼","COLLEGE OF COMPUTER SCIENCE"),
        ("huixing","汇星楼","HUIXING BUILDING"),
        ("swim-north","北夏馆","BEIXIA SWIMMING HALL"),
        ("swim-south","南秋馆","NANQIU SWIMMING HALL"),
        ("library-circulation","流通与咨询厅","CIRCULATION AND INFORMATION"),
        ("library-electronic","电子阅览室","ELECTRONIC READING ROOM"),
        ("archives","档案馆","SZU ARCHIVES"),
    ):
        sign(asset,chinese,roman)

