"""Truthful, readable high-resolution one-page summary for measured Gazebo runs.

No imputation: missing, failed and not-run states remain visible. RMSE and time
are computed only for completed trials and labeled with their sample counts.
"""
import math
from pathlib import Path

COLORS={'PID':'#3266aa','PurePursuit':'#e5a244','LQR':'#2c9c82','MPC':'#8867bb'}


def make_dashboard(folder, cases, rows, controllers):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    from matplotlib.colors import ListedColormap
    folder=Path(folder)
    if not rows:return
    by={(r['case'],r['controller']):r for r in rows}
    sc={name:[r for r in rows if r['controller']==name and r['status']=='completed'] for name in controllers}
    attempted={name:[r for r in rows if r['controller']==name] for name in controllers}
    def num(value):
        try:
            v=float(value)
            return v if math.isfinite(v) else None
        except (ValueError,TypeError):return None
    def metric(c,key):
        vals=[num(r.get(key)) for r in sc[c]]
        vals=[v for v in vals if v is not None]
        return float(np.mean(vals)) if vals else None
    with plt.rc_context({'font.size':10,'axes.titlesize':12,'axes.labelsize':10}):
        fig=plt.figure(figsize=(15.2,9.4),facecolor='white')
        fig.suptitle('A* Reference Tracking | Four Controller Gazebo Experiment',
                     fontsize=18,fontweight='bold',y=.985,color='#192638')
        fig.text(.04,.947,'Success and failure status shown for every run. RMSE/time use completed runs only.',
                 color='#66768a',fontsize=10)
        axes=fig.subplots(2,2,gridspec_kw={'height_ratios':[1.,1.36],'hspace':.32,'wspace':.24})
        ax=axes[0,0]
        rates=[];den=[]
        for c in controllers:
            n=len(attempted[c]);d=sum(r.get('status')=='completed' for r in attempted[c]);den.append((d,n))
            rates.append(100*d/n if n else 0)
        bars=ax.bar(controllers,rates,color=[COLORS.get(c,'#777777') for c in controllers],width=.65)
        for bar,(success,total),p in zip(bars,den,rates):
            ax.text(bar.get_x()+bar.get_width()/2,p+3,f'{success}/{total}  ({p:.0f}%)',
                    ha='center',fontsize=9,fontweight='medium')
        ax.set(ylim=(0,115),ylabel='Reached-goal rate (%)',title='01  Goal Reached')
        ax.spines[['top','right']].set_visible(False);ax.grid(axis='y',alpha=.15)
        ax=axes[0,1]
        metrics=[metric(c,'rmse_cross_track_m') for c in controllers]
        heights=[x if x is not None else 0 for x in metrics]
        bars=ax.bar(controllers,heights,color=[COLORS.get(c,'#777777') for c in controllers],width=.65)
        roof=max(heights+[.01])
        for bar,m,c in zip(bars,metrics,controllers):
            label=f'{m:.3f}m (n={len(sc[c])})' if m is not None else 'N/A'
            ax.text(bar.get_x()+bar.get_width()/2,bar.get_height()+roof*.04,label,ha='center',fontsize=9)
        ax.set(ylim=(0,roof*1.3),ylabel='Cross-track RMSE (m)',title='02  Tracking Error · Completed Only')
        ax.spines[['top','right']].set_visible(False);ax.grid(axis='y',alpha=.15)
        ax=axes[1,0]
        names=list(cases)
        states=np.full((len(names),len(controllers)),0,dtype=int)
        for i,c in enumerate(names):
            for j,t in enumerate(controllers):
                r=by.get((c,t))
                if r:states[i,j]=3 if r['status']=='completed' else (2 if r['status']=='aborted' else 1)
        cm=ListedColormap(['#e8eef3','#8997a6','#ecc172','#6bb48e'])
        ax.imshow(states,cmap=cm,vmin=0,vmax=3,interpolation='nearest',aspect='auto')
        ax.set_xticks(range(len(controllers)),labels=controllers)
        ax.set_yticks(range(len(names)),labels=[x.split('_')[0] for x in names])
        for i in range(len(names)):
            for j in range(len(controllers)):
                r=by.get((names[i],controllers[j]));tag=(r['status'] if r else 'not_run')
                label={'completed':'PASS','aborted':'STOP','execution_failed':'ERR','reset_failed':'ERR'}.get(tag,'N/A')
                ax.text(j,i,label,ha='center',va='center',fontsize=10,fontweight='bold',
                        color='#143326' if label=='PASS' else '#343943')
        ax.set_title('03  Scenario × Controller | Full Outcome Matrix')
        ax.tick_params(length=0)
        ax=axes[1,1]
        metric_names=['Elapsed time (s)','Driven distance (m)','Compute time (ms)']
        keys=['elapsed_wall_s','measured_distance_m','mean_control_compute_ms']
        xloc=np.arange(len(keys),dtype=float);width=.20
        # normalized by max for legible display across different units.
        vals=np.array([[metric(c,k) or np.nan for k in keys] for c in controllers])
        maxima=np.array([max([v for v in vals[:,j] if np.isfinite(v)]+[1e-6]) for j in range(len(keys))])
        for i,c in enumerate(controllers):
            normalized=np.nan_to_num(vals[i]/maxima,nan=0.)
            bars=ax.bar(xloc+(i-1.5)*width,normalized,width,color=COLORS.get(c,'#777777'),label=c)
            for j,bar in enumerate(bars):
                if np.isfinite(vals[i,j]):
                    ax.text(bar.get_x()+bar.get_width()/2,bar.get_height()+.02,
                            f'{vals[i,j]:.1f}',ha='center',fontsize=7,rotation=90)
        ax.set_xticks(xloc,labels=metric_names)
        ax.set(ylim=(0,1.40),title='04  Other Metrics | Completed Only (scaled axes)')
        ax.set_ylabel('Relative to largest value for each metric')
        ax.grid(axis='y',alpha=.13);ax.spines[['top','right']].set_visible(False)
        ax.legend(fontsize=8,ncol=2,frameon=False,loc='upper right')
        fig.text(.04,.02,'Source: Gazebo /odom trajectories. No independent ground-truth position or collision counter; no missing data imputed.',
                 fontsize=9,color='#66768a')
        fig.subplots_adjust(left=.075,right=.96,top=.91,bottom=.09)
        out=folder/'figures'/'00_optimization_dashboard.png'
        out.parent.mkdir(parents=True,exist_ok=True)
        fig.savefig(out,dpi=165,facecolor='white')
        plt.close(fig)
        return out
