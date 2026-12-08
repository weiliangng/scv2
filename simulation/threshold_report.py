"""Postprocess matched continuous and threshold/burst experiments; no live plots."""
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
    out=HERE/'results/threshold_comparison'; out.mkdir(exist_ok=True)
    # Refresh the earlier matrix table from full saved summaries, without rerunning physics.
    from matrix import write_report
    from scv2_sim.run import write_csv
    matrix_path=HERE/'results/threshold_burst'
    if (matrix_path/'summary.csv').exists():
        with (matrix_path/'summary.csv').open() as file: matrix_rows=list(csv.DictReader(file))
        for row in matrix_rows:
            s=json.loads((matrix_path/(row['case']+'_seed'+row['seed']+'_'+row['mode']+'_summary.json')).read_text())
            for key in ('activation_policy','buffer_rmse_J','energy_wait_s','burst_s','switching_edges'):
                row[key]=s[key]
            for key,value in list(row.items()):
                if isinstance(value,str) and key not in ('case','mode','activation_policy'):
                    row[key]=float(value) if value else None
            row['seed']=int(row['seed'])
            for key in ('windows_charge','windows_discharge'): row[key]=int(row[key])
        write_csv(matrix_path/'summary.csv',matrix_rows)
        write_report(matrix_path,matrix_rows,False,False)
    groups=[('Random demand, 16 s idle / 4 s active','random_steps_both','target30_trial','threshold_burst'),
            ('Near-budget idle, 70 W load / 80 W budget','near_budget_both','continuous_lowload','threshold_lowload')]
    spec=dict(claim='Threshold gating reduces switching time but permits larger energy excursions and fewer learning windows in these matched runs',
              visual_form='Time-series small multiples with exact-value table',metric=['ideal buffer','switch enable','learned charge offset'],
              unit=['J','binary','A'],direction='Compare energy error, switching duration and learning coverage together',
              focal_series='Threshold/burst',baselines=['Continuous PI'],order=['Continuous PI','Threshold/burst'],
              dimensions_inches=[11,8.5],display_pixels=[1100,850],uncertainty='One synthetic seed (7), no confidence intervals',
              data=groups,annotations=['30 J target'],formats=['png','svg','html'],
              references=['Astra figures 5/6/9 (time-series grammar)','top_reference_set 7/11/12 (sparse lines)'])
    (out/'visual_spec.json').write_text(json.dumps(spec,indent=2))
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,
                         'axes.spines.right':False,'axes.linewidth':.6,'axes.edgecolor':'#888888','svg.fonttype':'none'})
    fig,axes=plt.subplots(3,2,figsize=(11,8.5),sharex='col',sharey='row')
    table=[]
    def read(path):
        with path.open() as f: rows=list(csv.DictReader(f))
        return {k:np.array([float(r[k]) for r in rows]) for k in rows[0]}
    for col,(label,case,base,new) in enumerate(groups):
        for folder,name,color,style in ((base,'Continuous PI','#888888','--'),(new,'Threshold/burst','#1F6F5F','-')):
            stem=HERE/'results'/folder/(case+'_seed7_adaptive')
            d=read(stem.with_suffix('.csv')); s=json.loads(Path(str(stem)+'_summary.json').read_text())
            for row,key in enumerate(('buffer_J','swen','offset_pos_A')):
                axes[row,col].plot(d['time_s'],d[key],color=color,ls=style,lw=1.1,label=name)
            duration=float(d['time_s'][-1]+.01)
            table.append(dict(case=case,policy=name,duration_s=duration,mean_buffer_J=s['mean_buffer_J'],
                              buffer_rmse_J=s['buffer_rmse_J'],switching_on_s=s['switching_on_s'],
                              duty_percent=100*s['switching_on_s']/duration,
                              charge_windows=s['accepted_windows'][0],discharge_windows=s['accepted_windows'][1]))
        axes[0,col].set_title(label,loc='left',fontsize=11,pad=12)
        axes[0,col].axhline(30,color='#555555',ls=':',lw=.7)
        axes[2,col].set_xlabel('Simulation time (s)')
    axes[0,0].set_ylabel('Ideal buffer (J)'); axes[0,0].set_ylim(0,62)
    axes[1,0].set_ylabel('Switching (0/1)'); axes[1,0].set_ylim(-.1,1.2); axes[1,0].set_yticks([0,1])
    axes[2,0].set_ylabel('Learned charge offset (A)')
    for ax in axes.flat: ax.grid(axis='y',color='#eeeeee',lw=.5)
    fig.suptitle('Threshold gating trades switching time for energy excursions',x=.09,ha='left',fontsize=15,y=.98)
    handles,labels=axes[0,0].get_legend_handles_labels()
    fig.legend(handles,labels,frameon=False,ncol=2,loc='upper left',bbox_to_anchor=(.08,.946))
    fig.text(.09,.025,'Matched synthetic plant and noise, seed 7; adaptive controller in both policies. Dotted line: 30 J target. No confidence intervals.',fontsize=9)
    fig.subplots_adjust(left=.09,right=.98,bottom=.10,top=.84,wspace=.14,hspace=.28)
    fig.savefig(out/'comparison.png',dpi=200); fig.savefig(out/'comparison.svg'); plt.close(fig)
    with (out/'comparison.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(table[0])); w.writeheader(); w.writerows(table)
    rows=''.join('<tr><td>'+html.escape(r['case'])+'</td><td>'+r['policy']+'</td>'+''.join(
        '<td>'+ (str(r[k]) if isinstance(r[k],int) else f'{r[k]:.2f}')+'</td>'
        for k in ('duration_s','mean_buffer_J','buffer_rmse_J','duty_percent','charge_windows','discharge_windows'))+'</tr>' for r in table)
    (out/'report.html').write_text('''<!doctype html><meta charset="utf-8"><title>30 J threshold experiment</title>
<style>body{font:16px system-ui;max-width:1150px;margin:40px auto;padding:0 20px;color:#222}img{width:100%}table{width:100%;border-collapse:collapse}td,th{padding:10px;text-align:right;border-bottom:1px solid #ddd}td:nth-child(-n+2),th:nth-child(-n+2){text-align:left}a{color:#1f6f5f}</style>
<h1>30 J threshold and low-power burst experiment</h1><p>Both policies retain the same fast path and seeded calibration. Threshold mode allows charge only above 30 J and discharge below it. Near budget, it reuses the 25/30 W mode hysteresis, 2 ms load average and 50 W pulses; pulses start at 50/20 J and stop at 30 J. Ordinary on/off dwell remains. This is deliberate low-load hysteresis, not exact 30 J tracking.</p>
<img src="comparison.png" alt="Matched energy, switching and learned offset trajectories for two demand scenarios">
<table><tr><th>Scenario</th><th>Policy</th><th>Duration (s)</th><th>Mean buffer (J)</th><th>Overall RMSE (J)</th><th>Switching duty (%)</th><th>Charge windows</th><th>Discharge windows</th></tr>'''+rows+'''</table>
<p>RMSE uses the ideal power-balance buffer over the entire run, including idle and burst operation; lower is closer to 30 J. Switching duty is modeled enable time, not a measured efficiency gain. Learning windows require 0.6 s of valid contiguous operation; short pulses do not qualify. There are no accepted threshold-mode windows in these runs. This reduces learning opportunities and does not improve calibration by itself.</p>
<p>Both runs use independent physical and measurement noise. The left scenario uses 16 s idle at 25 W followed by 4 s random activity. The right scenario is a 10 s near-budget idle test at 70 W, with the same reduced idle noise. Initial buffer is 30 J. Single seed, synthetic affine plant, no hardware validation or confidence intervals. The prior continuous traces are retained from target30_trial; threshold and low-load configurations are saved alongside their traces.</p>
<p>Threshold mode switches off on stale energy feedback; continuous mode retains its budget-minus-margin fallback. Neither difference is exercised during these two plotted intervals. Voltage locks still override transfer. Full/empty-capacitor runs are in the <a href="../threshold_burst/report.html">threshold matrix</a>, and the <a href="../threshold_smoke/report.html">25-case smoke</a> checks execution rather than convergence.</p>
<p><a href="comparison.csv">Exact values</a> · <a href="comparison.svg">Vector figure</a> · <a href="visual_spec.json">Figure assumptions</a></p>''',encoding='utf-8')
    print(out/'report.html')


if __name__=='__main__': main()
