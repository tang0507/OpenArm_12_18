"""Static research figures. All values come from the measured trace."""
import csv,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import fontManager
from fontTools.ttLib import TTFont

E=Path(__file__).resolve().parents[1]/'evidence/phase2'
for weight in ('Regular','Bold'):
    f=Path('/usr/share/fonts/opentype/noto')/f'NotoSansCJK-{weight}.ttc'
    out=E.parents[1]/'log/phase2'/f'tc-{weight}.otf'
    TTFont(str(f),fontNumber=3).save(str(out))
    fontManager.addfont(str(out))
rows=list(csv.DictReader((E/'timeseries.csv').open()))
data=json.loads((E/'metrics.json').read_text())
def col(k):return np.array([float(r[k]) for r in rows])
sim,wall,cost=map(col,['sim_s','wall_s','compute_ms'])
caps,bullet,line=map(col,['capsule_mm','bullet_mm','line_mm'])
teal,blue,gold,ink,gray='#007d78','#31528b','#bb5811','#152f47','#476279'
plt.rcParams.update({'font.family':'Noto Sans CJK TC','font.size':10,'axes.titleweight':'bold',
    'axes.spines.top':False,'axes.spines.right':False,'axes.spines.left':False,
    'axes.labelcolor':gray,'text.color':ink,'axes.edgecolor':'#bacad6',
    'xtick.color':gray,'ytick.color':gray,'axes.titlecolor':ink,'axes.unicode_minus':False})
fig=plt.figure(figsize=(13,12),facecolor='white')
grid=fig.add_gridspec(3,2,height_ratios=[1.2,1,1],top=.865,bottom=.068,left=.078,right=.965,hspace=.57,wspace=.26)
fig.text(.078,.947,'OpenArm 雙臂最短距離與運算效能',fontsize=21,weight='bold')
fig.text(.078,.911,f"Isaac Sim 6.0.1     /     {len(rows):,} 筆雙臂回授     /     模擬 {sim[-1]:.2f} 秒，牆鐘 {wall[-1]:.2f} 秒     /     平均每牆鐘秒 {data['wall_hz']:.2f} 筆",fontsize=12,color=gray)
a,b,c,d,e=[fig.add_subplot(x) for x in (grid[0,:],grid[1,0],grid[1,1],grid[2,0],grid[2,1])]
axes=[a,b,c,d,e]
for i,(ax,title) in enumerate(zip(axes,('雙臂最短間隙隨時間變化','中心線距離與膠囊表面間隙','最近的左右臂配對','每筆距離計算耗時','計算耗時分布'))):
    ax.set_title(f'{i+1:02d}    {title}',loc='left',fontsize=13,pad=15)
    ax.grid(axis='y',color='#e1e8ed')
    ax.set_axisbelow(True)
    ax.tick_params(axis='y',length=0,pad=6)
    if i<3:
        ax.set_xlim(0,sim[-1])
        ax.set_xlabel('模擬時間（秒）')
        ax.axvspan(data['stages']['approach']['sim_s'],data['stages']['separate']['sim_s'],color='#e3f3ef',zorder=-3)
for ax in (a,b):
    ax.set_ylabel('距離（mm）')
    ax.plot(sim,caps,color=teal,lw=2.5,label='膠囊表面')
a.plot(sim,bullet,color=blue,lw=2,ls='--',label='Bullet 凸包重算')
a.set_ylim(15,245)
a.legend(frameon=False,loc='lower left',ncol=2)
spans=list(data['stages'].values())
for k,label in enumerate(['','左臂','右臂','雙臂前伸','靠近','遠離']):
    start=spans[k]['sim_s']
    end=spans[k+1]['sim_s'] if k+1<len(spans) else sim[-1]
    if not k:continue
    a.text((start+end)/2,216,label,ha='center',color=gray)
    if k>1:a.axvline(start,lw=.75,color='#aec2cc',ls=':')
for values,dy,color in [(caps,-18,teal),(bullet,28,blue)]:
    i=np.argmin(values)
    a.annotate(f'{values[i]:.2f} mm',xy=(sim[i],values[i]),xytext=(sim[i]-3.,values[i]+dy),
               ha='right',color=color,weight='bold',arrowprops=dict(arrowstyle='-',color=color))
b.plot(sim,line,color=gold,lw=2.2,label='有限線段')
b.set_ylim(0,294)
b.legend(frameon=False,loc='lower left',ncol=2)
for key,delta,color,lab in [('line',.075,gold,'有限線段'),('capsule',-.075,teal,'膠囊表面')]:
    y=np.array([{'L1/R1':0,'L5/R5':1}[r[key+'_pair']] for r in rows])
    c.step(sim,y+delta,where='post',color=color,lw=2.5,label=lab)
c.set_ylim(-.65,1.6)
c.set_yticks([0,1],['L1 / R1','L5 / R5'])
c.legend(frameon=False,ncol=2,loc='upper left')
for t in data['switches']['capsule'][1:]:
    c.text(t['sim_s'],.4,f"{t['sim_s']:.2f} s",rotation=90,ha='right',va='center',color=teal,fontsize=9)
d.scatter(wall,cost,s=4,c=blue,alpha=.48,linewidths=0)
d.set_xlim(0,wall[-1])
d.set_ylim(0,10.4)
d.set_xlabel('牆鐘時間（秒）')
d.set_ylabel('計算耗時（ms）')
e.hist(cost,bins=np.arange(0,10.21,.2),color=blue,alpha=.9)
e.set_xlim(0,10)
e.set_xlabel('每筆耗時（ms）')
e.set_ylabel('筆數')
p95=np.percentile(cost,95)
d.axhline(p95,color=gold,ls='--',lw=1.5)
d.text(1,p95+.32,f'P95  {p95:.2f} ms',color=gold,backgroundcolor='white')
for v,h,label,color in [(np.median(cost),.90,'中位數',teal),(p95,.79,'P95',gold)]:
    e.axvline(v,color=color,ls='--',lw=1.5)
    e.text(4.3,h,f'{label}  {v:.2f} ms',transform=e.get_xaxis_transform(),color=color)
fig.text(.078,.014,'綠色底紋代表靠近階段。計算耗時包含 FK、配對計算與當下的凸包接觸檢查，未計入 ROS 傳輸及繪圖。',color=gray)
fig.savefig(E/'overview.png',dpi=150)
fig.savefig(E/'overview.pdf')
fig.canvas.draw()
for i,ax in enumerate(axes,1):
    bb=ax.get_tightbbox(fig.canvas.get_renderer()).transformed(fig.dpi_scale_trans.inverted())
    fig.savefig(E/f'figure{i}.png',dpi=160,bbox_inches=bb.padded(.16))
