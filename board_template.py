"""Full-scale mechanical template for 70 x 50 mm perfboard. Top view, millimetres."""
from pathlib import Path
from xml.etree.ElementTree import Element,SubElement,ElementTree
from robodog import POSTS,ROOT
svg=Element('svg',xmlns="http://www.w3.org/2000/svg",width="80mm",height="63mm",viewBox="0 0 80 63")
def node(tag,**attrs):
    return SubElement(svg,tag,{k.replace('_','-'):str(v) for k,v in attrs.items()})
def x(v):return 40+v
def y(v):return 30-v
def label(a,b,s,size=1.5):
    node('text',x=x(a),y=y(b),font_family="sans-serif",font_size=size,fill="#172b27").text=s
node('rect',x=5,y=5,width=70,height=50,fill="white",stroke="#15423a",stroke_width=.28)
for i in range(-13,14):
    for j in range(-9,10):
        node('circle',cx=x(i*2.54),cy=y(j*2.54),r=.14,fill='#afbcb7')
for i in range(-9,10):
    for j in [-9,1]:
        node('circle',cx=x(i*2.54),cy=y(j*2.54),r=.58,fill="none",stroke='#327393',stroke_width=.22)
for i in range(-3,5):
    for j,color in [(3,'#544642'),(4,'#be5145'),(5,'#c4812d'),(6,'#28916b')]:
        node('circle',cx=x(i*2.54),cy=y(j*2.54),r=.7,fill=color)
for px,py in POSTS:
    node('circle',cx=x(px),cy=y(py),r=1.2,fill="white",stroke='#b33e39',stroke_width=.25)
    for dx,dy in [(1.5,0),(0,1.5)]:
        node('line',x1=x(px-dx),x2=x(px+dx),y1=y(py-dy),y2=y(py+dy),stroke='#77211d',stroke_width=.16)
label(-32,4.8,'USB');label(24,4.8,'НОС →')
label(-16,-7,'ESP32-DevKitC V4 · WROOM-32E',1.8)
label(-9,17.4,'0   1   2   3   4   5   6   7',1.35)
label(-33,20,'IMU');label(17,20,'5 V')
label(-34,-28.7,'Вид сверху · красные кресты Ø2,4 · штыри 2,54 мм',1.65)
node('path',d='M 56 59 v 1 h 10 v -1',stroke='#172b27',stroke_width=.25,fill="none")
node('text',x=58,y=62,font_size=1.5,font_family="sans-serif").text='10 мм'
ElementTree(svg).write(ROOT/'carrier_1to1.svg',encoding='utf-8',xml_declaration=True)
