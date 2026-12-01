"""Sections through the shoulder, PA pilot and M3 screw, cut from the same assembly as the fit check."""
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.path as mpath
from matplotlib.patches import PathPatch,Patch
import manifold3d as mf
import trimesh
from shoulder import (OUT,placement,horn_centres,hole_centres,horn_heads,pa_heads,
                      PA_Z,PA_Y,OUT_RIGHT)
from check_shoulder import bolt_axis,union
from check_motion import solid
from derive import read,LEGS
PAPER='#faf9f3';INK='#26352f';SHELL='#cb8651';CASE='#9bafa6';STEEL='#596878';HORN='#c1cdd1'
def section(ax,cs,color):
    vertices=[];codes=[]
    for ring in cs.to_polygons():
        vertices.extend([*ring,ring[0]])
        codes.extend([mpath.Path.MOVETO]+[mpath.Path.LINETO]*(len(ring)-1)+[mpath.Path.CLOSEPOLY])
    if vertices:ax.add_patch(PathPatch(mpath.Path(vertices,codes),fc=color,ec=INK,lw=.65))
def draw(ms):
    leg=LEGS[0];r,h=leg[:2];T=placement(ms,leg);inv=np.linalg.inv(T)
    def loc(j):
        m=ms[j].copy();m.apply_transform(inv);return solid(m)
    shell=solid(trimesh.load_mesh(OUT/'ST3215_Shoulder.stl'));roll=union([loc(j) for j in range(r,r+6)])
    horn=loc(h+6).rotate([0,0,bolt_axis(horn_centres(ms,leg,T))])
    studs=[mf.Manifold.cylinder(6,1.5,1.5,40).translate([x,y,-2]) for x,y in hole_centres()]
    screws=union([*studs,*horn_heads(hole_centres())]);pas=union(pa_heads()+[
        mf.Manifold.cylinder(6,1.,1.,40).rotate([0,90,0]).translate([OUT_RIGHT-6,y,PA_Z]) for y in [-PA_Y,PA_Y]])
    fig,axs=plt.subplots(1,3,figsize=(13.8,4.9),facecolor=PAPER)
    fig.subplots_adjust(left=.028,right=.99,bottom=.22,top=.73,wspace=.13)
    for ax in axs:
        ax.set_aspect('equal');ax.set_axis_off()
    ax=axs[0];section(ax,shell.slice(1),SHELL)
    for y in [-PA_Y,PA_Y]:
        ax.plot([OUT_RIGHT+2,OUT_RIGHT-3],[y,y],color=STEEL,lw=2)
    for x,y in hole_centres():ax.plot(x,y,'+',c=STEEL,ms=5)
    ax.set(xlim=(-24,25),ylim=(-18,18),title='Вид со стороны качалки')
    def cut(ax,y):
        for m,color in [(roll,CASE),(loc(h+1),CASE),(horn,HORN),(shell,SHELL),(screws,STEEL),(pas,STEEL)]:
            section(ax,m.rotate([90,0,0]).slice(y),color)
    ax=axs[1];cut(ax,PA_Y);ax.set(xlim=(-23,24),ylim=(-20,8),title='Разрез через саморез PA2 × 6')
    ax=axs[2];cut(ax,hole_centres()[-1][1]);ax.set(xlim=(-23,24),ylim=(-20,8),title='Разрез через винт M3 × 6')
    fig.text(.035,.91,'Печатное плечо одной лапы',size=24,weight='bold',color=INK)
    fig.text(.036,.837,'ST-3215-C018   /   сборочные разрезы в нейтральном положении',size=12,color=INK)
    fig.legend(handles=[Patch(color=c,label=t) for c,t in [(SHELL,'Печатная обойма'),(CASE,'Корпуса приводов'),(HORN,'Качалка бедра'),(STEEL,'Крепёж')]],
               loc='lower center',bbox_to_anchor=(.5,.095),ncol=4,frameon=False,fontsize=11)
    fig.text(.5,.045,'PA2 входит в глубокий пилот на 2,4 мм. M3 входит в диск качалки на 2,0 мм.',ha='center',size=11,color=INK)
    fig.savefig(OUT.parent/'shoulder_sections.png',dpi=150);plt.close(fig)
if __name__=='__main__':draw(read(Path(sys.argv[1])))
