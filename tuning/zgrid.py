import sys, os
os.environ["RERO_TEAM"]="isla-rero-r1-shlokvenga"
sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import run as R
from island import Track, run
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt, numpy as np
c=R.load_controller(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),'controller.py'))
names=sys.argv[2:]; k=(len(names)+1)//2; fig,axs=plt.subplots(2,k,figsize=(4*k,8)); axs=axs.flat
for ax,n in zip(axs,names):
    t=Track(n); r=run(c,t,seed=int(os.environ.get("SEED",0)),record=True); p=np.array(r['path'])
    fr=(np.arange(t.n)+0.5)/t.n
    ax.plot(*t.a.T,'-',color='0.7',lw=3)
    for kind,col in (("shade","g"),("sand","orange"),("gap","b")):
        m=np.array([t.zone(f,kind) for f in fr])
        if m.any(): ax.plot(*t.a[m].T,'.',color=col,ms=3)
    ax.plot(*p.T,'r-',lw=1); e=p[-1]
    # zoom around where it left the path: first point >5cm off
    d=np.array([np.hypot(*(t.a-q).T).min() for q in p[::5]]); i=np.argmax(d>0.04)*5
    q=p[i]; ax.set_xlim(q[0]-0.35,q[0]+0.35); ax.set_ylim(q[1]-0.35,q[1]+0.35); ax.set_aspect('equal'); ax.set_title("%s %.0f%%"%(os.path.basename(n),100*r['progress']))
fig.tight_layout(); os.makedirs(os.path.dirname(os.path.abspath(sys.argv[1])),exist_ok=True); fig.savefig(sys.argv[1],dpi=60)
