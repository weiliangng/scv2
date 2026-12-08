"""Plot matched target experiments, including storage lockout and frozen PI state."""
import csv
import json
from pathlib import Path
import numpy as np

HERE=Path(__file__).resolve().parent


def main():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    paths=[HERE/'results/target30_trial',HERE/'results/target40_trial']
    out=HERE/'results/energy_targets';out.mkdir(exist_ok=True)
    (out/'visual_spec.json').write_text(json.dumps({'claim':'Full storage blocks charging while opposite-direction discharge can resume; target regulation is conditional on available transfer',
        'data':[str(p) for p in paths],'pattern':'full_capacitor','controller':'adaptive','seed':7,
        'units':['W','V','J','binary','W'],'figure_inches':[11,10],
        'series_order':['30 J target teal solid','40 J target gray dashed'],
        'uncertainty':'One matched synthetic realization; no confidence intervals',
        'shading':'Requested direction blocked by capacitor voltage, 30 J run',
        'outputs':['availability.png','availability.svg','report.html']},indent=2))
    def read(p):
        with p.open() as f: rows=list(csv.DictReader(f))
        return {k:np.array([float(r[k]) for r in rows]) for k in rows[0]}
    data=[read(p/'full_capacitor_seed7_adaptive.csv') for p in paths]
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,'axes.spines.right':False,
                         'axes.linewidth':.6,'axes.edgecolor':'#888888','svg.fonttype':'none'})
    fig,axes=plt.subplots(5,1,figsize=(11,10),sharex=True)
    t=data[0]['time_s']
    axes[0].plot(t,data[0]['load_W'],color='#777777',lw=.8)
    axes[0].plot(t,data[0]['budget_W'],color='#333333',ls='--',lw=.8)
    axes[0].set_ylabel('Demand / budget (W)')
    for d,color,ls,label in zip(data,['#1F6F5F','#888888'],['-','--'],['30 J target','40 J target']):
        axes[1].plot(d['time_s'],d['vcap_V'],color=color,ls=ls,label=label,lw=1.1)
        axes[2].plot(d['time_s'],d['buffer_J'],color=color,ls=ls,lw=1.1)
    axes[1].legend(frameon=False,ncol=2,loc='lower left')
    axes[1].axhline(26.25,color='#555555',ls=':',lw=.8)
    axes[1].set_ylabel('Capacitor (V)')
    axes[2].axhline(30,color='#1F6F5F',ls=':',lw=.7)
    axes[2].axhline(40,color='#888888',ls=':',lw=.7)
    axes[2].set_ylabel('Ideal buffer (J)');axes[2].set_ylim(-2,64)
    axes[3].step(t,data[0]['swen'],color='#1F6F5F',where='post',lw=.8)
    axes[3].set_ylabel('Switching (0/1)');axes[3].set_yticks([0,1]);axes[3].set_ylim(-.1,1.2)
    axes[4].plot(t,data[0]['pi_z_W'],color='#1F6F5F',lw=1.1)
    axes[4].set_ylabel('30 J PI integral (W)');axes[4].set_xlabel('Simulation time (s)')
    mask=data[0]['voltage_blocked']>0
    edges=np.diff(np.r_[False,mask,False].astype(int)); starts=np.flatnonzero(edges==1);ends=np.flatnonzero(edges==-1)
    for ax in axes:
        ax.grid(axis='y',color='#eeeeee',lw=.5)
        for a,b in zip(starts,ends): ax.axvspan(t[a],t[min(b,len(t)-1)],color='#C84B31',alpha=.08)
    fig.suptitle('Regulate only when the requested transfer is available',x=.13,ha='left',fontsize=15)
    fig.text(.13,.94,'Starts with a full capacitor. Red shading: requested direction voltage-blocked in the 30 J run.',fontsize=10,color='#555555')
    fig.text(.13,.018,'Synthetic 5 F plant, seed 7. Switching and PI-state panels show the 30 J run only. Plots use 100 Hz telemetry; noise extends above that rate.',fontsize=8)
    fig.subplots_adjust(left=.13,right=.98,top=.90,bottom=.07,hspace=.22)
    for suffix in ('png','svg'):fig.savefig(out/('availability.'+suffix),dpi=180)
    plt.close(fig)
    table=[]
    for p in paths:
        with (p/'summary.csv').open() as f: summaries=list(csv.DictReader(f))
        for s in summaries:
            if s['mode']!='adaptive':continue
            values=[s['case']]+[f'{float(s[k]):.2f}' if s[k] else 'N/A' for k in ('target_energy_J','controllable_energy_rmse_J','pi_active_s','voltage_blocked_s','switching_while_voltage_blocked_s')]
            table.append('<tr>'+''.join('<td>'+v+'</td>' for v in values)+'</tr>')
    (out/'report.html').write_text('''<!doctype html><meta charset="utf-8"><title>Storage-aware energy targets</title>
<style>body{font:16px system-ui;max-width:1150px;margin:35px auto;padding:0 15px;color:#222}img{width:100%}table{border-collapse:collapse;width:100%;font-size:14px}td,th{padding:8px;text-align:right;border-bottom:1px solid #ddd}td:first-child,th:first-child{text-align:left}a{color:#1f6f5f}</style>
<h1>30 J versus 40 J with directional storage availability</h1><p>Both targets use identical initial buffer, load/noise, seed and the same availability gates. This isolates target choice. All cases have physical and measurement noise. PI/adaptive energy hysteresis is removed; voltage hysteresis remains.</p>
<img src="availability.png" alt="Load, capacitor voltage, buffer energy, switching disable and frozen PI integral">
<p>Full storage cannot consume additional power when chassis demand is below the allowance, so the buffer can rise to 60 J even with a 30 J target. Charging is disabled there; discharge is still allowed. Red shading is actual voltage-blocked time, not an energy deadband. No switching remains enabled while voltage-blocked.</p>
<table><tr><th>Adaptive case</th><th>Target (J)</th><th>Active RMSE (J)</th><th>PI active (s)</th><th>Blocked (s)</th><th>Blocked switching (s)</th></tr>'''+''.join(table)+'''</table><p>Active RMSE excludes off, blocked and known-limited regulation. Read it with active duration; full-run averages may be dominated by unreachable operation. Single synthetic seed, no confidence intervals or hardware guarantee. <a href="../target30_trial/report.html">All 30 J runs and configurations</a> | <a href="../target40_trial/report.html">All 40 J runs and configurations</a>.</p>''',encoding='utf-8')
    print(out/'report.html')


if __name__=='__main__':main()
