import json, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
import sys
D=sys.argv[1] if len(sys.argv)>1 else 'runs/'; OUT=sys.argv[2] if len(sys.argv)>2 else './'
runs=[('run_bypass_fixed','without CBF','#9c9c9c','#666666'),('run_cbf_fixed','with CBF (fixed scaling)','#257de0','#338ced')]
def load(n):
    L=json.load(open(D+n+'.json')); t=np.array([x['t'] for x in L]); tr=np.array([x['truth'] for x in L])
    pc=np.array([x['perceived'] if x['perceived'] is not None else np.nan for x in L]); return t,tr,pc
t,tr,pc=load('run_bypass_fixed'); w=(t>25)&(t<45); print('perception bias (perceived - true), obstacle in front: mean %.3f m, median %.3f m'%(np.nanmean(pc[w]-tr[w]),np.nanmedian(pc[w]-tr[w])))
for mode,surf,ink,ink2,grid in [('light','#ffffff','#191919','#666666','#e6e6e6'),('dark','#191919','#efefef','#9c9c9c','#383838')]:
    fig,axs=plt.subplots(2,1,figsize=(8.2,5.2),dpi=200,sharex=True); fig.patch.set_facecolor(surf)
    for ax,key,title in [(axs[0],'pc','Distance perceived by the depth camera'),(axs[1],'tr','True distance (FR3 collision meshes vs obstacle)')]:
        ax.set_facecolor(surf)
        for n,lab,cl,cd in runs:
            t,tr,pc=load(n); y=pc if key=='pc' else tr
            ax.plot(t,y,color=cl if mode=='light' else cd,lw=2 if 'CBF' in lab and 'without' not in lab else 1.6,label=lab)
        ax.axhline(0.20,color=ink2,lw=1,ls='--'); ax.text(69.5,0.205,'d_safe = 0.20 m',color=ink2,fontsize=7.5,ha='right',va='bottom')
        ax.axvspan(25,45,color=ink2,alpha=0.08,lw=0)
        ax.set_ylim(0,0.6); ax.set_xlim(0,70); ax.grid(color=grid,lw=0.7); ax.tick_params(colors=ink2,labelsize=7.5,length=0)
        for s in ax.spines.values(): s.set_visible(False)
        ax.set_title(title,loc='left',color=ink,fontsize=9,fontweight='bold'); ax.set_ylabel('m',color=ink2,fontsize=8)
    axs[0].legend(loc='upper right',fontsize=7.5,frameon=False,labelcolor=ink)
    axs[1].set_xlabel('time [s]   (shaded: obstacle standing in front of the pentagon)',color=ink2,fontsize=8)
    fig.suptitle('Closed-loop simulation: FR3 tracking the pentagon while an obstacle steps in',x=0.01,ha='left',color=ink,fontsize=10.5,fontweight='bold')
    fig.tight_layout(); fig.savefig(OUT+f'sim_closed_loop_{mode}.png',facecolor=surf); plt.close(fig)
