"""Russian assembly views in millimetres for the printed parts."""
from pathlib import Path
from shapely.geometry import Polygon as Outline
from thigh import design as thigh_design, END, face_frame
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle,Circle,Polygon
from service_deck import FRAME,POSTS,BANDS,LOOM,guides
from sensor_mounts import MICO,DIRECT
from body_frame import FRONT,REAR,IDLE_FRONT,IDLE_REAR,WALL,PASSIVE_THICK
root=Path(__file__).resolve().parent
fig,axs=plt.subplots(4,2,figsize=(13,16),layout='constrained')
fig.patch.set_facecolor('#f5f4ed')
def prepare(ax,title):
    ax.set_facecolor('#fcfbf5');ax.set_title(title,loc='left',fontsize=13,fontweight='bold');ax.set_aspect('equal');ax.axis('off')
def dot(ax,x,y,r=1.6):ax.add_patch(Circle((x,y),r,facecolor='white',edgecolor='#293d35',lw=1))
def rect(ax,x,y,w,h,c):ax.add_patch(Rectangle((x,y),w,h,facecolor=c,edgecolor='#37463d',lw=1))
def label(ax,x,y,tx,ty,t):
    ax.annotate(t,(x,y),(tx,ty),fontsize=8,arrowprops={'arrowstyle':'-','color':'#506459'},ha='center',va='center')
a=axs[0,0];prepare(a,'Верхняя дека · вид сверху')
rect(a,-88.5,-27,219,54,'#c6a474')
for x,y in FRAME:dot(a,x,y)
for x,y,w,h,_ in guides():rect(a,x-w/2,y-h/2,w,h,'#9f794b')
rect(a,-64,-15,60,30,'#849e91');rect(a,14,-20,64,40,'#8da690')
for x,y in POSTS:dot(a,x,y)
for x in [-52,-16]:rect(a,x-5,-17,10,34,'#4a5d50')
for x,y in LOOM:rect(a,x-2.3,y-.95,4.6,1.9,'white')
for y in [-7,7]:dot(a,120,y)
label(a,-34,14,-40,44,'Пакет до 65 × 32 × 25 мм\nдва ремня 10 мм');label(a,46,18,55,43,'Плата-носитель FR4\n64 × 40 × 1,6');label(a,120,-7,112,-43,'Опоры переднего\nдальномера')
a.set_xlim(-100,145);a.set_ylim(-61,63)
a=axs[0,1];prepare(a,'Нижняя дека · вид снизу')
rect(a,-87,-27,216,54,'#c6a474')
for x,y in FRAME:dot(a,x,y)
rect(a,-24,-9,30,18,'#f2f0e5')
for x,y in MICO:dot(a,x,y)
rect(a,14.1,-8.9,12.7,17.8,'#8da690')
for x,y in DIRECT:dot(a,x,y,1.1)
label(a,-9,6,-18,43,'MTF-01 · оптика вниз\n24,3 × 12 между осями');label(a,21,-5,42,-42,'Нижний VL53L4CD\nвинты со стороны оптики')
label(a,112,22.5,103,43,'M2,5 × 8\nв боковую гайку')
a.set_xlim(-100,145);a.set_ylim(-61,63)
a=axs[1,0];prepare(a,'Колено · разрез вдоль оси выходного вала')
rect(a,-32,-15,32,30,'#758479');rect(a,0,-10,2.5,20,'#adad9e');rect(a,2.5,-13,4,26,'#d5a36e')
for y in [-7,7]:
 rect(a,.5,y-.8,6,1.6,'#626b65');rect(a,6.5,y-1.8,3,3.6,'#58645c')
label(a,1.6,-9,-5,-22,'Качалка 25T\nØ14 по осям M3');label(a,4.7,10,14,21,'Голень 4 мм');label(a,7.7,-7,18,-17,'4 × M3 × 6\nзацепление 2 мм');a.set_xlim(-36,30);a.set_ylim(-27,26)
a=axs[1,1];prepare(a,'Отверстие нагрузки и резиновая стопа')
rect(a,0,-7,99,14,'#d5a36e');a.add_patch(Circle((0,0),13,color='#d5a36e'));a.add_patch(Polygon([(98,7),(111,5),(111,-5),(98,-7)],color='#d5a36e'))
for x,y,r in [(0,0,3.35),(7,0,1.7),(-7,0,1.7),(0,7,1.7),(0,-7,1.7),(100,0,2.2)]:dot(a,x,y,r)
a.add_patch(Circle((110.77,0),7.1,color='#3d4941'));a.add_patch(Circle((110.77,0),5.2,color='#b79b77'))
label(a,100,1,75,20,'Точка приложения силы\n100 мм от оси');label(a,110.8,-5,97,-22,'Кольцо 10 × 2 мм');a.text(-7,-21,'7 Н × 0,100 м = 0,70 Н·м',fontsize=9)
a.set_xlim(-16,125);a.set_ylim(-31,30)
a=axs[2,0];prepare(a,'Центральная рама · вид сверху без дек')
for y in [-32,28]:rect(a,REAR,y,FRONT-REAR,4,'#c6a474')
for x in [REAR,FRONT-WALL]:rect(a,x,-32,WALL,64,'#d5ac7a')
for cap,sgn,drive in [(IDLE_REAR,-1,REAR),(IDLE_FRONT,1,FRONT)]:
    rect(a,min(cap,cap+sgn*PASSIVE_THICK),-28.55,PASSIVE_THICK,57.1,'#c6a474')
    for y in [-16,16]:
        rect(a,min(drive,cap)+3,y-9,abs(cap-drive)-6,18,'#81958a')
for x,y in FRAME:dot(a,x,y,1.42)
label(a,FRONT-2,-16,80,-48,'Ведущая качалка\nM3 × 8 изнутри')
label(a,IDLE_REAR-2,16,-93,48,'Одинаковые торцы\nM3 × 8 снаружи')
a.set_xlim(-137,180);a.set_ylim(-61,63)
a=axs[2,1];prepare(a,'Крепление нижней деки · разрез через гайку')
rect(a,-5.2,0,9.5,7.4,'#c6a474');rect(a,-5.2,-3.6,9.5,3.6,'#849e91')
rect(a,-2.9,1.8,7.2,2.4,'#fcfbf5');rect(a,-2.5,1.8,5,2,'#a3a9a4')
rect(a,-1.25,-3.6,2.5,8,'#687773');rect(a,-2.25,-6.1,4.5,2.5,'#687773')
label(a,3.3,3,9,7.2,'Гайка M2,5\nзагрузка сбоку')
label(a,-3.6,.9,-9,5,'Опорная полка\n1,8 мм')
label(a,.8,-5.0,8,-7.0,'M2,5 × 8\nдека 3,6 мм')
a.set_xlim(-13,14);a.set_ylim(-9,10)
a=axs[3,0];prepare(a,'Бедро · вид вдоль осей двух приводов')
carrier=thigh_design()
for end,col in zip(END,['#96aa9f','#d4ae82']):
    for ring in carrier.slice(end[2]+end[3]*2).to_polygons():
        p=Outline(ring)
        a.add_patch(Polygon(ring,closed=True,facecolor=col if p.exterior.is_ccw else '#fcfbf5',edgecolor='#48594e',lw=.7))
    for x,y in face_frame(end)[1]:dot(a,x,y,1.55)
label(a,33.8,3.98,20,31,'4 × PA2 × 6 со стороны\nразъёмов бедренной сервы')
label(a,74.27,-20.5,76,-39,'4 × PA2 × 6 с обратной стороны\nдля коленной сервы')
a.set_xlim(-22,125);a.set_ylim(-49,43)
a=axs[3,1];prepare(a,'Саморез бедра · разрез по монтажной оси')
rect(a,-5,-4,5,8,'#84978c');rect(a,0,-3,3.6,6,'#d4ae82')
rect(a,-3,-.8,3,1.6,'#fcfbf5');rect(a,0,-1.2,3.6,2.4,'#fcfbf5')
rect(a,-2.25,-.9,5.85,1.8,'#69736e');rect(a,3.6,-1.95,1.45,3.9,'#59665e')
label(a,-2.7,0,-6,5.2,'Запас до дна\n0,6 мм');label(a,1.9,-2.4,1,-6.4,'Пластик до головки\n3,6 мм');label(a,-1.2,.75,-1.6,7.6,'Вход в корпус сервы\n2,4 мм');label(a,4.5,.7,7.9,4.7,'PA2 × 6\nбез шайбы')
a.set_xlim(-9,11);a.set_ylim(-8.5,9.5)
fig.savefig(root/'assembly_guide.png',dpi=150,bbox_inches='tight');plt.close(fig)
