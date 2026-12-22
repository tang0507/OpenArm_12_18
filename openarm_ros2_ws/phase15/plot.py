"""Compare the original and lab joint-velocity experiments. No live robot I/O."""
from pathlib import Path
import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

e=Path(__file__).resolve().parents[1]/'evidence'
fig,axes=plt.subplots(1,2,figsize=(11,4.2),sharey=True,layout='constrained')
for h,ax in zip([100,120],axes):
    for k,(name,label,color) in enumerate([('phase1','V2, n=120','#737e94'),('phase15','Lab, n=24','#00796e')]):
        with (e/name/'ab.csv').open() as f:
            rows=[r for r in csv.DictReader(f) if int(r['ms'])==h]
        assert len(rows)==[120,24][k]
        data=[np.array([float(r['rel_rmse'])*100 for r in rows if r['axis']==a])
              for a in ['vx','vy','vz','wx','wy','wz']]
        x=np.arange(6)+(-.12 if not k else .12)
        ax.vlines(x,[min(a) for a in data],[max(a) for a in data],color=color,lw=2.2)
        ax.scatter(x,[np.median(a) for a in data],color=color,marker='os'[k],s=43,label=label)
    ax.axhline(15,color='#a43826',ls='--',lw=1.2)
    ax.set_xticks(range(6),['vX','vY','vZ','ωX','ωY','ωZ'])
    ax.set_title(f'{h} ms horizon',loc='left')
    ax.set_ylim(0,16)
    ax.set_axisbelow(True)
    ax.grid(axis='y',alpha=.18)
    ax.spines[['top','right']].set_visible(False)
axes[0].set_ylabel('Steady relative RMSE (%)')
axes[1].legend(loc='lower right',frameon=False,ncol=2)
fig.suptitle('DLS tracking at 10 Hz simulation time  |  median and range, 15% limit',fontsize=14)
fig.savefig(e/'phase15/dls.png',dpi=160)
