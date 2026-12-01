"""Generate the metric targets used by track.py. Pages are landscape A4."""
from pathlib import Path
import os
from reportlab.lib.pagesizes import A4, landscape
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen.canvas import Canvas
from track import ANCHORS, BOARD_SIDE, BODY_SIDE, BODY_ID, DICT, GRID, TILE, cv

FONT = next(Path(p) for p in [os.environ.get('TRACK_FONT', ''), '/System/Library/Fonts/Supplemental/Arial.ttf',
                              '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 'C:/Windows/Fonts/arial.ttf'] if Path(p).is_file())
pdfmetrics.registerFont(TTFont('Main', str(FONT)))
dst = Path(__file__).with_name('camera_targets.pdf')
c = Canvas(str(dst), pagesize=landscape(A4), invariant=True)
c.setTitle('Полигон робособаки | мишени камеры')


def label(x, y, s, size=11):
    c.setFont('Main', size)
    c.drawString(x*mm, y*mm, s)


def rect(x, y, w, h):
    c.rect(x*mm, y*mm, w*mm, h*mm, fill=1, stroke=0)


def tag(i, x, y, side):
    pixels = cv.aruco.generateImageMarker(DICT, i, 6)
    for row, column in zip(*((pixels == 0).nonzero())):
        rect(x-side/2+column*side/6, y+side/2-(row+1)*side/6, side/6, side/6)


def ruler():
    c.setLineWidth(.26*mm)
    for x in [178, 278]:
        c.line(x*mm, 8*mm, x*mm, 12*mm)
    c.line(178*mm, 10*mm, 278*mm, 10*mm)
    label(178, 13, 'Контрольные 100 мм', 9)


label(12, 196, 'Неподвижный ориентир трассы', 18)
label(12, 188, 'Закрепите лист целиком на плоской площадке. Печать на A4, масштаб 100%.')
for i, (x, y) in ANCHORS.items():
    tag(i, 148.5+x, 103+y, BOARD_SIDE)
label(109, 106, '+X   по ходу трассы  →', 13)
label(109, 96, '+Y   влево по ходу  ↑', 11)
ruler()
c.showPage()
label(12, 196, 'Метка на корпус', 18)
label(12, 185, 'Вырежьте по тонкой линии вместе с белыми полями. Чёрный квадрат имеет сторону 54 мм.')
label(12, 177, 'Закрепите на жёсткой ровной площадке. Стрелка должна смотреть вдоль корпуса к носу.')
tag(BODY_ID, 148.5, 104, BODY_SIDE)
c.setLineWidth(.15*mm)
c.rect(109*mm, 66*mm, 79*mm, 76*mm)
label(137, 69, 'К носу  →', 10)
label(12, 39, 'Измерьте смещение центра чёрного квадрата относительно начала осей корпуса.')
label(12, 31, 'Оси в миллиметрах: X вперёд, Y влево, Z вверх.')
ruler()
c.showPage()
label(12, 198, 'Калибровка камеры', 16)
label(12, 190, '10 × 7 клеток по 22 мм. Наклейте лист на ровную жёсткую основу. Оставьте белую рамку.', 10)
for row in range(GRID[1]+1):
    for col in range(GRID[0]+1):
        if (row+col)%2 == 0:
            rect(38.5+col*TILE, 26+row*TILE, TILE, TILE)
ruler()
c.showPage()
c.save()
