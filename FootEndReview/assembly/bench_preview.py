"""Render two views from the released R29 single-leg STEP, using the original assembly order."""
from PIL import Image, ImageDraw, ImageFont

from original_exchange import BASE, cad, draw_panel, triangles


def main():
    directory=BASE/"r29"
    bodies=cad.solids(cad.read(directory/"bench_oe_head.step"))
    assert len(bodies)==165
    bench=[]
    for i,part in enumerate(bodies):
        if 100<=i<=104:
            color=(213,145,75)
        elif i==105:
            color=(77,152,167)
        elif 106<=i<161:
            color=(97,167,153) if abs(cad.metrics(part)[0]-1393.618)<.01 else (214,188,153)
        elif i>=161:
            color=(75,86,98)
        else:
            color=(154,169,183)
        bench.append((triangles(part),color))
    img=Image.new("RGB",(1500,870),"#f9faf8")
    draw=ImageDraw.Draw(img)
    font=lambda n:ImageFont.truetype("C:/Windows/Fonts/msyh.ttc",n)
    draw.text((52,33),"R29 单足控制台架",font=font(44),fill="#173944")
    draw.text((55,100),"Waveshare 编码器 N20  ·  CF12-6 Pitch  ·  双销功能足",font=font(23),fill="#4b666b")
    draw_panel(draw,bench,[1.25,1.15,.63],(65,182,660,490))
    draw_panel(draw,bench[105:],[1.35,.95,.62],(815,177,545,495))
    draw.text((70,697),"装在原台架上的功能足",font=font(25),fill="#173944")
    draw.text((820,697),"专用转接叉、双销与收回态足头",font=font(25),fill="#173944")
    draw.line((54,765,1445,765),fill="#acc4c5",width=2)
    for x,c,title in [(65,"#d5914b","N20 电机与垫片"),(430,"#4d98a7","专用转接叉"),(780,"#61a799","一体足端背座"),(1140,"#d6bc99","对接机构")]:
        draw.rectangle((x,803,x+21,824),fill=c)
        draw.text((x+30,794),title,font=font(22),fill="#203941")
    img.save(directory/"bench.png")


if __name__=="__main__":
    main()
