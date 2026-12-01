"""Render the nominal 188 g flat-floor runs from walk-loads.mjs."""
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator
import numpy as np

root = Path(__file__).resolve().parents[1]
report = json.loads((root/'checks/walk_loads.json').read_text())
flat = {r['style']: r for r in report['trials'] if r['id'] == 'flat'}
traces = {key: np.array(value) for key, value in report['traces'].items()}
old, new = '#8f6550', '#18706c'
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10, 'axes.spines.right': False,
                     'axes.spines.top': False, 'axes.edgecolor': '#a8ada9', 'axes.titleweight': 'bold',
                     'axes.titlelocation': 'left', 'axes.titlesize': 12, 'svg.fonttype': 'none'})
fig, (bar, trace, feet) = plt.subplots(3, 1, figsize=(9.2, 7.6), height_ratios=[2.2, 1.65, 1],
                                       gridspec_kw={'hspace': .62})
fig.subplots_adjust(left=.18, right=.975, top=.86, bottom=.085)
fig.text(.055, .951, 'Нагрузка восьми серв при ходьбе', size=20, weight='bold', color='#193833')
fig.text(.055, .913, '8 FEETECH FS90  ·  188 г с батареей  ·  ровная плита  ·  20 секунд в MuJoCo',
         size=10.5, color='#52625b')
slots = np.arange(8)
for idx, (style, color, label) in enumerate([('original',old,'Исходный · 1,15 Гц'),('smooth',new,'Плавный · 0,95 Гц')]):
    bar.bar(slots+(idx-.5)*.34, [j['rms_mNm'] for j in flat[style]['joints']], .33, color=color, label=label)
bar.set_title('Среднеквадратичный момент за весь заезд', pad=8)
bar.set_ylabel('мН·м')
legs = ['Передняя левая', 'Передняя правая', 'Задняя левая', 'Задняя правая']
bar.set_xticks(slots, ['Бедро', 'Колено'] * len(legs))
for i, leg in enumerate(legs):
    first = 2 * i
    bar.plot([first - .35, first + 1.35], [-.16, -.16], transform=bar.get_xaxis_transform(),
             color='#a8ada9', lw=.7, clip_on=False)
    bar.text(first + .5, -.19, leg + ' лапа', transform=bar.get_xaxis_transform(),
             ha='center', va='top', fontsize=9, weight='semibold')
bar.set_ylim(0,35)
bar.legend(loc='upper right', frameon=False, ncol=2, fontsize=9)
for axis in (bar,trace):
    axis.grid(axis='y', alpha=.2); axis.set_axisbelow(True)
for style,color,label in [('original',old,'Исходный'),('smooth',new,'Плавный')]:
    t = traces[style]
    trace.plot(t[:,0], t[:,2], color=color, lw=1.05, label=label, alpha=.86)
for sign in (-1,1):
    trace.axhline(sign*63.74, color='#555d59', ls=(0,(3,4)), lw=.75)
trace.set_title('Момент переднего левого колена во времени', pad=7)
trace.set(xlim=(4,6.4), ylim=(-74,74), ylabel='мН·м', yticks=[-64,0,64])
trace.legend(loc='upper right', bbox_to_anchor=(1,1.28), ncol=2, frameon=False, fontsize=9)
trace.xaxis.set_major_locator(MultipleLocator(.4))
t = traces['smooth']
for i in range(4):
    mask = t[:,9+i] > .5
    edges = np.diff(np.r_[False,mask,False].astype(int))
    intervals = [(t[start,0], (stop-start)*.002) for start,stop in zip(np.where(edges==1)[0],np.where(edges==-1)[0])]
    feet.broken_barh(intervals, (3-i-.29,.58), facecolors=new if i in (0,3) else '#5490aa')
feet.set_title('Когда лапа касается плиты при плавном шаге',pad=7)
feet.set(xlim=(4,6.4), ylim=(-.6,3.6), yticks=[3,2,1,0], yticklabels=legs, xlabel='Время от старта, с')
feet.xaxis.set_major_locator(MultipleLocator(.4))
fig.text(.18,.015,'Пунктир на графике колена — предел момента ±63,7 мН·м.',
         color='#53645d',size=8.8)
fig.savefig(root/'checks/walk_loads.png',dpi=155)
