"""Print the unloaded neutral posture from the lab's CAD. All drawing coordinates are millimetres."""
import json
from pathlib import Path

import numpy as np
import trimesh
from matplotlib.font_manager import FontProperties, findfont
from PIL import Image, ImageDraw
from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.lib.utils import ImageReader
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen.canvas import Canvas

HERE = Path(__file__).resolve().parent
LEGS = [('FL', 'Передняя левая'), ('FR', 'Передняя правая'),
        ('RL', 'Задняя левая'), ('RR', 'Задняя правая')]
INK = '#152d32'
DIM = '#42575e'


def text(page, x, y, value, size=9, bold=False, color=INK):
    page.setFillColor(HexColor(color))
    page.setFont('TemplateBold' if bold else 'Template', size)
    page.drawString(x*mm, y*mm, value)


def line(page, p, q):
    page.line(p[0]*mm, p[1]*mm, q[0]*mm, q[1]*mm)


def diagram(page, meshes, pivots, axis, direction, side_view):
    # Draw the exact triangle silhouettes, including the printed shoulder and shin.
    ppm = 6
    image = Image.new('L', (210*ppm, 208*ppm), 255)
    draw = ImageDraw.Draw(image)
    vertices = [mesh.vertices*1000 + pivot for mesh, pivot in zip(meshes, pivots)]
    all_u = np.concatenate([xyz[:,axis]*direction for xyz in vertices])
    x0 = 7-all_u.min() if side_view else 203-all_u.max()
    y0 = 230
    for mesh, xyz, grey in zip(meshes, vertices, [210, 226, 202]):
        uv = np.column_stack((ppm*(x0+xyz[:,axis]*direction), ppm*(247-y0-xyz[:,2])))
        for tri in np.rint(uv).astype(int)[mesh.faces].tolist():
            draw.polygon([tuple(point) for point in tri], fill=grey)
    # A transparent white colour key lets the two projections share the same paper.
    page.drawImage(ImageReader(image), 0, 39*mm, 210*mm, 208*mm, mask=[255,255])
    projected = [(x0+p[axis]*direction,y0+p[2]) for p in pivots]
    page.setLineWidth(.23*mm)
    page.setStrokeColor(HexColor('#57767a'))
    page.setDash(1.25*mm,.85*mm)
    for a,b in zip(projected,projected[1:]):
        line(page,a,b)
    page.setDash()
    for i,(x,y) in enumerate(projected):
        page.setFillColor(HexColor('#ffffff'))
        page.setStrokeColor(HexColor(INK))
        page.circle(x*mm,y*mm,1.65*mm,fill=1,stroke=1)
        page.setFillColor(HexColor(INK))
        page.setFont('TemplateBold', 6.5)
        page.drawCentredString(x*mm,(y-.82)*mm,str(i+1))
    # Local dashed datum is level when the mounted chassis is level.
    x,y=projected[0]
    line(page,(x-5,y),(x-2,y));line(page,(x+2,y),(x+5,y))


def main():
    for name,weight in [('Template','normal'),('TemplateBold','bold')]:
        pdfmetrics.registerFont(TTFont(name,findfont(FontProperties(family='DejaVu Sans',weight=weight))))
    assembly = trimesh.load_scene(HERE/'assembly.glb').geometry
    shoulder = trimesh.load_scene(HERE/'shoulder_fixture.glb').geometry
    frames = json.loads((HERE.parent/'lab/src/geometry.json').read_text())['legs']
    page = Canvas(str(HERE/'neutral_template.pdf'),pagesize=A4,invariant=True)
    page.setTitle('Нейтраль лапы ST3215 · шаблон 1:1')
    for (leg,title),g in zip(LEGS,frames):
        left=leg.endswith('L')
        meshes=[src[leg.lower()+'_'+joint] for src,joint in
                [(shoulder,'roll'),(assembly,'hip'),(assembly,'knee')]]
        pivots=np.cumsum([[0,0,0],g['hip'],g['knee'],g['toe']],axis=0)*1000
        text(page,8,282,f'{title} лапа',20,True)
        text(page,165,284,leg+'   /   1:1',12,True)
        text(page,8,273,'Нейтраль ST3215 с печатным плечом. Корпус горизонтален, лапа свободно висит.',9)
        text(page,8,266,'Совместите контуры в обоих видах. При взгляде держите лист параллельно плоскости вида.',8.5)
        text(page,8,254,'Снаружи · нос '+('влево' if left else 'вправо'),10,True)
        text(page,115,254,'Сзади · наружу '+('влево' if left else 'вправо'),10,True)
        diagram(page,meshes,pivots,0,-1 if left else 1,True)
        diagram(page,meshes,pivots,1,-1,False)
        text(page,8,35,'1  Отведение      2  Бедро      3  Колено      4  Расчётная точка стопы',9,True)
        text(page,8,28,'Метки 1–3 проходят через оси модели. Видимые головки винтов могут быть смещены.',8)
        text(page,8,22,'Печать A4, 100%. Проверьте линейкой обе шкалы.',8)
        page.setLineWidth(.32*mm)
        page.setStrokeColor(HexColor(INK))
        for a,b in [((9,10),(59,10)),((9,8),(9,12)),((59,8),(59,12)),
                    ((199,8),(199,28)),((197,8),(201,8)),((197,28),(201,28))]:
            line(page,a,b)
        text(page,26,13,'50 мм',8)
        text(page,181,17,'20 мм',8)
        page.showPage()
    page.save()


if __name__=='__main__':
    main()
