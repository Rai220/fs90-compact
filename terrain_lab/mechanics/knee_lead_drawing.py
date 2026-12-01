"""Two true-scale A4 assembly templates; all page coordinates and projections are in mm."""
import argparse
import numpy as np
from pathlib import Path
import subprocess
import tempfile
import matplotlib
matplotlib.use('Agg')
matplotlib.rcParams['pdf.fonttype']=42
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import PathPatch
from matplotlib.path import Path as DrawPath
from shapely.geometry import Polygon
from shapely.ops import unary_union

from derive import LEGS, ROOT, read
from knee_lead import centerline, components
from thigh import datum, installed

INK='#1d342f'
TEAL='#267986'


def outline(m,axes):
    projected=m.triangles[:,:,axes]
    edges=projected[:,1:]-projected[:,:1]
    area=edges[:,0,0]*edges[:,1,1]-edges[:,0,1]*edges[:,1,0]
    return unary_union([Polygon(t) for t in projected[area>1e-6]])


def draw(path):
    ms=read(path);leg=LEGS[0];H,M=datum(ms,0,leg)
    def local(m):
        matrix=np.eye(4);matrix[:3,:3]=M.T;matrix[:3,3]=-M.T@H
        result=m.copy();result.apply_transform(matrix);return result
    body=[local(installed(ms,0,leg)[0][1])]+[local(ms[j+k]) for j in leg[1:3] for k in range(3)]
    meshes=[(m,'#eddec5' if i==0 else '#dce4df') for i,m in enumerate(body)]
    meshes.extend([(mesh,'#c0d1c8' if name=='plugs' else '#586760') for name,mesh,_ in components()[1:]])
    silhouettes={axis:[(outline(m,axis),color) for m,color in meshes] for axis in [(0,2),(0,1)]}
    with PdfPages(ROOT/'mechanics/knee_lead_template.pdf', metadata={'Title':'Провод колена · шаблон прокладки 1:1'}) as pdf:
        for profile in ['standard','short']:
            p=centerline(profile,200)
            lengths=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
            mark=lengths[len(p)//2];length=lengths[-1]
            num=lambda v:f'{v:.1f}'.replace('.',',')
            fig=plt.figure(figsize=(210/25.4,297/25.4));ax=fig.add_axes([0,0,1,1])
            ax.set(xlim=(0,210),ylim=(0,297),aspect='equal');ax.axis('off')
            def note(x,y,txt,size=9,bold=False,color=INK,**kw):
                ax.text(x,y,txt,fontsize=size,weight='bold' if bold else 'normal',color=color,va='top',**kw)
            def line(x0,y0,x1,y1,color=INK,lw=.7):
                ax.plot([x0,x1],[y0,y1],color=color,lw=lw,solid_capstyle='butt')
            def part(poly,origin,color):
                for face in getattr(poly,'geoms',[poly]):
                    if face.geom_type!='Polygon':continue
                    rings=[np.array(r.coords)+origin for r in (face.exterior,*face.interiors)]
                    shape=DrawPath.make_compound_path(*[DrawPath(r,closed=True) for r in rings])
                    ax.add_patch(PathPatch(shape,facecolor=color,edgecolor='#88988e',lw=.42))
            def axes_view(axes,origin):
                for poly,color in silhouettes[axes]:part(poly,origin,color)
                projected=p[:,axes]+origin
                ax.plot(*projected.T,color='#7cb7bd',lw=6.*72/25.4,alpha=.58,solid_capstyle='butt')
                ax.plot(*projected.T,color=TEAL,lw=.75)
                mid=projected[len(p)//2]
                ax.plot(*mid,marker='+',markersize=10,markeredgewidth=1.4,color='#a24e30')
            note(12,287,'Провод колена',19,True)
            note(12,277,'Прокладка на печатном бедре  ·  FEETECH ST-3215-C018',10)
            note(198,285,'1:1   /   A4',11,True,ha='right')
            line(12,267,198,267,'#9aada2')
            note(12,263,'Вид со стороны узкой перемычки',11,True)
            note(12,256,'Совместите центры осей с отметками «бедро» и «колено».',9)
            origin=np.array([35.,200.])
            axes_view((0,2),origin)
            for x,label in [(0,'БЕДРО'),(101.83,'КОЛЕНО')]:
                ax.plot(35+x,200,marker='+',color=INK,markersize=7)
                note(35+x,153,label,7,True,ha='center')
            note(155,237,'Между выходами\nиз штекеров',9)
            note(155,223,num(length)+' мм',16,True)
            note(155,204,'От бедренного\nштекера до метки',9)
            note(155,190,num(mark)+' мм',15,True,color=TEAL)
            note(155,174,'Крестом отмечена\nсередина стяжки.',8)
            line(12,146,198,146,'#bbc6bd')
            note(12,141,'Вид вдоль валов',11,True)
            note(12,134,'Проверьте форму провода в обеих проекциях.',9)
            axes_view((0,1),np.array([35.,109.]))
            note(155,119,'Диаметр жгута\nв расчёте до 6 мм.\n\nСтяжка 2,5 мм.\nГоловка со стороны\nколенного привода.',8.5)
            note(12,77,'Сборка одной ноги',11,True)
            note(12,69,'1. Снимите поддержки из окон. Поставьте две сервы. Вставьте штекеры до посадки.',9)
            note(12,61,'2. Отмерьте длину вдоль провода от спинки бедренного штекера, поставьте метку.',9)
            note(12,53,'3. Обведите стяжкой узкую стенку центрального окна со стороны колена. Совместите',9)
            note(16,47,'метку с серединой стяжки. Зафиксируйте провод, сохранив обе дуги.',9)
            note(12,38,'4. Подсоедините плечо и голень. Без питания проверьте оба крайних положения.',9)
            line(12,22,62,22);line(12,20,12,24);line(62,20,62,24)
            note(12,18,'Контрольные 50 мм',8)
            note(82,24,'Печать 100%, фактический размер.',9,True)
            note(82,18,'После печати измерьте контрольный отрезок линейкой.',8)
            pdf.savefig(fig);plt.close(fig)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mesh_dir',type=Path,nargs='?');args=parser.parse_args()
    if args.mesh_dir:draw(args.mesh_dir)
    else:
        with tempfile.TemporaryDirectory() as d:
            subprocess.run(['node',str(ROOT/'lab/import-step.cjs'),d],check=True);draw(Path(d))
