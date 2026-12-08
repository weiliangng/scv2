"""Post-run startup-drive report; preserve rejected/no-learning outcomes."""
import csv
import html
import json
from pathlib import Path

import numpy as np

HERE=Path(__file__).resolve().parent


def main():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out=HERE/'results/startup_reversals'
    conditions=[('Threshold/burst, fixed calibration',out,'pi'),
                ('Threshold/burst, adaptive',out,'adaptive'),
                ('Continuous, adaptive',HERE/'results/startup_reversals_continuous','adaptive')]
    summaries=[]; traces={}
    for label,folder,mode in conditions:
        stem=folder/('startup_reversals_seed7_'+mode)
        summaries.append((label,json.loads(Path(str(stem)+'_summary.json').read_text())))
        with stem.with_suffix('.csv').open() as file: rows=list(csv.DictReader(file))
        traces[label]={k:np.array([float(r[k]) for r in rows]) for k in rows[0]}
    diagnostic=json.loads((out/'rejection_diagnostics.json').read_text())
    spec=dict(claim='The startup drive provides both electrical directions; qualification counters, not elapsed motion, determine learning progress',
              visual_form='Aligned time-series panels and exact-value table',metric=['physical load','ideal referee buffer','accepted learning windows'],
              unit=['W','J','count'],direction='Compare buffer behavior with qualification coverage; no universal ranking',
              focal_series='Threshold/burst, adaptive',baseline='Continuous, adaptive',
              order=[x[0] for x in conditions],dimensions_inches=[11,9],display_pixels=[1100,900],
              uncertainty='One synthetic seed (7); no confidence intervals',
              sources=[str(x[1]) for x in conditions],annotations=['30 J target','one 10 s forward/backward cycle'],
              formats=['png','svg','html'],references=['Astra time-series figures 5/6/9','top_reference_set 7/11/12'])
    (out/'visual_spec.json').write_text(json.dumps(spec,indent=2))
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,
                         'axes.spines.right':False,'axes.linewidth':.6,'axes.edgecolor':'#888888','svg.fonttype':'none'})
    fig,axes=plt.subplots(3,1,figsize=(11,9))
    d=traces['Threshold/burst, adaptive']; t=d['time_s']; early=t<=10
    axes[0].plot(t[early],d['load_W'][early],color='#999999',lw=.7)
    axes[0].plot(t[early],d['load_base_W'][early],color='#252525',lw=1)
    axes[0].set_ylabel('Load (W)'); axes[0].set_xlim(0,10)
    axes[0].set_title('One forward/back cycle: physical demand (gray), filtered base (black)',loc='left',fontsize=11,pad=10)
    axes[0].set_xlabel('Simulation time (s); this cycle repeats six times')
    for label,color,style in [('Continuous, adaptive','#888888','--'),('Threshold/burst, adaptive','#1F6F5F','-')]:
        d=traces[label]
        axes[1].plot(d['time_s'],d['buffer_J'],color=color,ls=style,lw=1,label=label)
        axes[2].step(d['time_s'],d['windows_pos']+d['windows_neg'],where='post',color=color,ls=style,lw=1.2)
    axes[1].axhline(30,color='#555555',ls=':',lw=.7)
    axes[1].set_ylabel('Ideal buffer (J)'); axes[1].set_ylim(-2,64)
    axes[1].legend(frameon=False,ncol=2,loc='upper left',bbox_to_anchor=(0,1.18),fontsize=10)
    axes[2].set_ylabel('Accepted windows\n(charge + discharge)')
    axes[2].set_xlabel('Simulation time (s)')
    for ax in axes[1:]: ax.set_xlim(0,60)
    for ax in axes: ax.grid(axis='y',color='#eeeeee',lw=.5)
    fig.suptitle('A minute of reversals tests whether the learner gets usable data',x=.1,ha='left',fontsize=15,y=.98)
    fig.text(.1,.935,'Same 5 F plant, seed 7, 20 V initial capacitor; independent physical and measurement noise up to 50 W each.',fontsize=10,color='#555555')
    fig.text(.1,.025,'Synthetic electrical demand, not a mechanical speed model. Dotted line: 30 J target. One realization, no confidence intervals.',fontsize=9)
    fig.subplots_adjust(left=.1,right=.98,top=.87,bottom=.09,hspace=.56)
    fig.savefig(out/'startup_comparison.png',dpi=200); fig.savefig(out/'startup_comparison.svg'); plt.close(fig)
    table=[]
    for label,s in summaries:
        table.append(dict(policy=label,mean_buffer_J=s['mean_buffer_J'],buffer_rmse_J=s['buffer_rmse_J'],
                          switching_on_s=s['switching_on_s'],charge_windows=s['accepted_windows'][0],
                          discharge_windows=s['accepted_windows'][1],rejected_windows=s['rejected_windows']))
    with (out/'comparison.csv').open('w',newline='') as file:
        w=csv.DictWriter(file,fieldnames=list(table[0])); w.writeheader(); w.writerows(table)
    body=''.join('<tr><td>'+html.escape(r['policy'])+'</td>'+''.join('<td>'+(str(v) if isinstance(v,int) else f'{v:.2f}')+'</td>' for k,v in r.items() if k!='policy')+'</tr>' for r in table)
    rejection=', '.join(f'{html.escape(k)}: {v}' for k,v in diagnostic['window_rejection_reasons'].items())
    (out/'report.html').write_text('''<!doctype html><meta charset="utf-8"><title>One-minute startup reversal test</title>
<style>body{font:16px system-ui;max-width:1150px;margin:40px auto;padding:0 20px;color:#222}img{width:100%}table{width:100%;border-collapse:collapse}td,th{padding:10px;text-align:right;border-bottom:1px solid #ddd}td:first-child,th:first-child{text-align:left}a{color:#1f6f5f}</style>
<h1>One-minute startup reversal drive</h1><p>Dashboard: choose <strong>60 s startup: accelerate, brake, reverse / both noise</strong>, click Load selected scenario, then Start simulation. Case ID: startup_reversals. Graphs appear after calculation finishes.</p>
<p>Six 10 s forward/backward cycles. Each five-second leg requests 1.4 s at 300 W acceleration, 0.8 s cruise (120 W forward / 160 W reverse), 1.8 s at -100 W regeneration, then 1 s stopped at 25 W. Backward acceleration still consumes positive power. The target passes through the existing 10 Hz filter and 2000 W/s limiter. Independent physical and sensing noise each extend to 1 kHz with up to 50 W peak. This is a demand surrogate, not a speed/torque model.</p>
<img src="startup_comparison.png" alt="First demand cycle, full-minute buffer trajectories and accepted learning-window counters">
<table><tr><th>Policy</th><th>Mean buffer (J)</th><th>Overall RMSE (J)</th><th>Switching on (s)</th><th>Charge windows</th><th>Discharge windows</th><th>Rejected windows</th></tr>'''+body+'''</table>
<p>Overall RMSE includes off, burst and limited operation. Window counts are identification opportunities, not a calibration confidence score. Fixed-calibration PI has learning disabled, so its zero windows do not indicate rejected attempts. Full final coefficients remain in the per-controller JSON summaries.</p>
<p><strong>The default threshold/burst adaptive run accepted zero windows.</strong> A minute of this drive does not calibrate the current learner under the full-noise assumptions. Exact full-rate candidate-window diagnostics: '''+rejection+'''. Rejection categories can overlap. See <a href="rejection_diagnostics.json">diagnostics</a> for sampled conditions; the 100 Hz trace can miss brief interruptions. No learning thresholds were relaxed to produce a favorable result.</p>
<p>The continuous-policy run uses the same drive, noise, seed and plant, with activation_policy=continuous. It is a separately labeled comparison, not the default. All runs start at 20 V capacitor voltage and 30 J referee buffer, retain the 5 F capacitor, and have no scheduled dropout within the minute. Buffer depletion is logged, with no HP damage model or early termination. One synthetic realization; no hardware validation or confidence intervals.</p>
<p><a href="startup_reversals_seed7_config.json">Scenario settings</a> · <a href="startup_reversals_seed7_adaptive.csv">Adaptive trajectory</a> · <a href="startup_reversals_seed7_adaptive_summary.json">Adaptive state and metrics</a> · <a href="comparison.csv">Comparison values</a> · <a href="startup_comparison.svg">Vector plot</a></p>''',encoding='utf-8')
    print(out/'report.html',flush=True)


if __name__=='__main__': main()
