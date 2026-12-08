"""Audit continuous calibration/retention runs and render post-run evidence."""
import csv
import html
import json
from pathlib import Path

import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE/'results/scv2_policy'
RUNS=['weighted_seed7_online','weighted_seed7_frozen','weighted_seed17_online','weighted_seed7_larger_online']
PARAMS=['gain_pos','gain_neg','offset_pos_A','offset_neg_A']


def read(path):
    with path.open() as file: rows=list(csv.DictReader(file))
    return {k:np.array([float(r[k]) for r in rows]) for k in rows[0]}


def map_error(d,gains,offsets):
    # RMS of affine forward-map differences on a fixed +/-2..8 A evaluation grid.
    u=np.linspace(2,8,25); total=0
    for sign,g,b,gkey,bkey in ((1,gains[0],offsets[0],'gain_pos','offset_pos_A'),(-1,gains[1],offsets[1],'gain_neg','offset_neg_A')):
        dg=d[gkey]-g; db=d[bkey]-b
        total+=dg*dg*np.mean(u*u)+2*dg*db*sign*np.mean(u)+db*db
    return np.sqrt(np.maximum(0,total/2))


def main():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    traces={}; checkpoints={}; manifests={}; summaries={}; audits={}; checks={}
    exact=[]
    for name in RUNS:
        folder=ROOT/name
        traces[name]=d=read(folder/'trajectory.csv')
        manifests[name]=m=json.loads((folder/'manifest.json').read_text())
        checkpoints[name]=cp=json.loads((folder/'checkpoints.json').read_text())
        summaries[name]=s=json.loads((folder/'summary.json').read_text())
        post=d['time_s']>=60; before=d['time_s']<60; at=np.flatnonzero(before)[-1]
        error=map_error(d,m['config']['gains'],m['config']['offsets'])
        gains_shift=np.maximum(abs(d['gain_pos']-d['gain_pos'][at]),abs(d['gain_neg']-d['gain_neg'][at]))
        offsets_shift=np.maximum(abs(d['offset_pos_A']-d['offset_pos_A'][at]),abs(d['offset_neg_A']-d['offset_neg_A'][at]))
        a=dict(calibration_map_rmse_A=float(error[at]),post_max_map_rmse_A=float(error[post].max()),
               post_final_map_rmse_A=float(error[-1]),post_max_gain_shift=float(gains_shift[post].max()),
               post_max_offset_shift_A=float(offsets_shift[post].max()),
               calibration_windows=[cp[0]['charge_windows'],cp[0]['discharge_windows']],
               final_windows=s['accepted_windows'])
        audits[name]=a
        checks[name+'_learns_both_directions']=min(a['calibration_windows'])>=12
        checks[name+'_calibration_map_error_below_150mA']=a['calibration_map_rmse_A']<.15
        checks[name+'_post_map_error_below_150mA']=a['post_max_map_rmse_A']<.15
        checks[name+'_voltage_protection']=s['voltage_dwell_violation_s']==0
        if 'larger' not in name:
            checks[name+'_retention_gain_below_one_percentage_point']=a['post_max_gain_shift']<.01
            checks[name+'_retention_offset_below_100mA']=a['post_max_offset_shift_A']<.1
        # After freshness expires, restart only after new aligned endpoints exist.
        for label in ('energy_dropout','both_dropout'):
            stage=next(x for x in m['stages'] if x['label']==label)
            gap=(d['time_s']>stage['start_s']+3.4)&(d['time_s']<stage['start_s']+5.69)
            checks[name+'_'+label+'_parameters_held']=all(np.ptp(d[k][gap])==0 for k in PARAMS)
        for index in (0,-1): exact.append(dict(run=name,checkpoint='60 s' if index==0 else '210 s',**cp[index]))
    online=traces[RUNS[0]]; frozen=traces[RUNS[1]]; before=online['time_s']<60; post=~before
    checks['matched_calibration_identical']=all(np.array_equal(online[k][before],frozen[k][before]) for k in PARAMS)
    checks['matched_exogenous_signals_identical']=all(np.array_equal(online[k],frozen[k]) for k in ('load_W','budget_W','load_base_W','load_noise_W','measurement_noise_W'))
    checks['frozen_map_bitwise_constant']=all(np.ptp(frozen[k][post])==0 for k in PARAMS)
    # Source fingerprints ensure the audited runs correspond to the implementation.
    from scv2_sim.model import source_manifest
    current=source_manifest()
    checks['source_hashes_match']=all(all(m['source'][k]==current[k] for k in ('simulation/scv2_sim/model.py','simulation/scv2_sim/run.py')) for m in manifests.values())
    report=dict(checks=checks,all_passed=all(checks.values()),runs=audits,
                scope='Synthetic constant-intrinsics runs; no hardware or arbitrary bias/timing guarantee. Thresholds are engineering acceptance checks, not statistical confidence.')
    (ROOT/'validation.json').write_text(json.dumps(report,indent=2))
    with (ROOT/'audit.csv').open('w',newline='') as file:
        rows=[dict(run=k,**{kk:vv for kk,vv in v.items() if not isinstance(vv,list)}) for k,v in audits.items()]
        w=csv.DictWriter(file,fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    spec=dict(claim='Applied-DAC weighted learning identifies the map during reversals and retains it through changed loads in the tested constant-intrinsics model',
              visual_form='Four parameter time-series panels plus two post-calibration drift panels',
              metric=['gain','offset','maximum displacement from 60 s map'],unit=['ratio','A','percentage points','mA'],
              direction='Accuracy to injected map and retention compared with frozen calibration',
              focal_series='Weighted online, seed 7',baseline='Frozen at 60 s, seed 7',
              series_order=['Weighted online','Frozen after calibration','Injected truth'],
              figure_inches=[11,10],drift_inches=[11,4],
              uncertainty='Two nominal seeds reported separately, one larger-tolerance stress; no confidence intervals',
              sources=RUNS,annotations=['60 s calibration boundary','later waveform stages'],
              formats=['png','svg','html','csv'],references=['Astra figures 5/6/9 time-series grammar','top_reference_set 7/11/12'])
    (ROOT/'visual_spec.json').write_text(json.dumps(spec,indent=2))
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,
                         'axes.spines.right':False,'axes.linewidth':.6,'axes.edgecolor':'#888888','svg.fonttype':'none'})
    m=manifests[RUNS[0]]; stages=m['stages']
    def decorate(ax):
        ax.grid(axis='y',color='#eeeeee',lw=.5); ax.axvline(60,color='#555555',ls=':',lw=.9)
        for i,stage in enumerate(stages):
            if i%2: ax.axvspan(stage['start_s'],stage['end_s'],color='#888888',alpha=.04,lw=0)
        ax.set_xlim(0,210)
    fig,axes=plt.subplots(4,1,figsize=(11,10),sharex=True)
    truths=[1.06,.94,.45,-.35]
    for ax,key,target,label in zip(axes,PARAMS,truths,['Charge gain','Discharge gain','Charge offset (A)','Discharge offset (A)']):
        ax.plot(online['time_s'],online[key],color='#1F6F5F',lw=1.3,label='Weighted online')
        ax.plot(frozen['time_s'],frozen[key],color='#888888',ls='--',lw=1,label='Frozen after 60 s')
        ax.axhline(target,color='#333333',ls=':',lw=.8,label='Injected truth')
        ax.set_ylabel(label); decorate(ax)
    axes[0].legend(frameon=False,ncol=3,loc='upper left',bbox_to_anchor=(0,1.45))
    names=['Calibrate','Idle','Near budget','Random','Accel/brake','Noisy idle','E loss','P+E loss','Repeat']
    for stage,name in zip(stages,names):
        axes[0].text((stage['start_s']+stage['end_s'])/2,1.08,name,transform=axes[0].get_xaxis_transform(),ha='center',fontsize=8)
    axes[-1].set_xlabel('Simulation time (s)')
    fig.suptitle('The weighted learner calibrates, then retains the map across loads',x=.11,ha='left',fontsize=15,y=.98)
    fig.text(.11,.935,'One continuous 210 s run; nominal plant, seed 7. The comparison freezes learning at 60 s and keeps PI active.',fontsize=10,color='#555555')
    fig.text(.11,.024,'Injected truth is evaluator-only. Physical and sensor noise are independent. Shading marks alternating waveform stages; no confidence intervals.',fontsize=9)
    fig.subplots_adjust(left=.11,right=.98,top=.84,bottom=.08,hspace=.28)
    fig.savefig(ROOT/'parameters.png',dpi=200); fig.savefig(ROOT/'parameters.svg'); plt.close(fig)
    fig,axes=plt.subplots(1,2,figsize=(11,4))
    for d,color,style,label in ((online,'#1F6F5F','-','Weighted online'),(frozen,'#888888','--','Frozen after 60 s')):
        at=np.flatnonzero(d['time_s']<60)[-1]; use=d['time_s']>=60
        gs=100*np.maximum(abs(d['gain_pos']-d['gain_pos'][at]),abs(d['gain_neg']-d['gain_neg'][at]))
        bs=1000*np.maximum(abs(d['offset_pos_A']-d['offset_pos_A'][at]),abs(d['offset_neg_A']-d['offset_neg_A'][at]))
        for ax,values in zip(axes,(gs,bs)): ax.plot(d['time_s'][use],values[use],color=color,ls=style,label=label,lw=1.2)
    for ax,label in zip(axes,('Max gain change (percentage points)','Max offset change (mA)')):
        decorate(ax); ax.set_xlim(60,210); ax.set_ylim(bottom=-.001); ax.set_ylabel(label); ax.set_xlabel('Simulation time (s)')
    handles,labels=axes[0].get_legend_handles_labels()
    fig.legend(handles,labels,frameon=False,loc='upper left',bbox_to_anchor=(.10,.90),ncol=2,fontsize=9)
    fig.suptitle('Post-calibration movement stays small in the nominal seed 7 run',x=.11,ha='left',fontsize=14,y=.98)
    fig.text(.11,.025,'Maximum across charge/discharge directions at each instant, relative to the final pre-60 s map. Other seeds/stress runs are in the tables.',fontsize=9)
    fig.subplots_adjust(left=.11,right=.98,top=.82,bottom=.20,wspace=.30)
    fig.savefig(ROOT/'retention.png',dpi=200); fig.savefig(ROOT/'retention.svg'); plt.close(fig)
    def table(rows,columns,labels):
        head='<tr>'+''.join('<th>'+html.escape(x)+'</th>' for x in labels)+'</tr>'
        body=''
        for row in rows:
            body+='<tr>'+''.join('<td>'+html.escape(f'{row[k]:.4f}' if isinstance(row[k],float) else str(row[k]))+'</td>' for k in columns)+'</tr>'
        return '<table>'+head+body+'</table>'
    fit=table(exact,['run','checkpoint','gain_pos','gain_neg','offset_pos_A','offset_neg_A','affine_map_rmse_A'],
        ['Run','At','Charge gain','Discharge gain','Charge offset (A)','Discharge offset (A)','Map RMS error (A)'])
    retention=table([dict(run=k,**v) for k,v in audits.items()],
        ['run','post_max_gain_shift','post_max_offset_shift_A','post_max_map_rmse_A','post_final_map_rmse_A'],
        ['Run','Max gain shift','Max offset shift (A)','Max map RMS error (A)','Final map RMS error (A)'])
    status='All acceptance checks passed.' if report['all_passed'] else 'Some acceptance checks failed; inspect validation.json.'
    (ROOT/'report.html').write_text('''<!doctype html><meta charset="utf-8"><title>Applied-DAC weighted learner validation</title>
<style>body{font:16px system-ui;max-width:1200px;margin:40px auto;padding:0 22px;color:#222}img{width:100%}table{width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums}td,th{padding:9px;text-align:right;border-bottom:1px solid #ddd}td:first-child,th:first-child{text-align:left}a{color:#1f6f5f}code{font-size:.9em}</style>
<h1>Applied-DAC weighted learner: calibration and retention</h1><p>'''+status+''' These are synthetic-model checks. Every algorithm now uses the common SCV2 burst/protection policy. Continuous PI targets 30 J without an energy-direction gate. The weighted observer models applied DAC/DIR/SWEN contributions and uses inverse estimated energy-error variance. Earlier threshold-gated results are historical and are not compared here.</p>
<p>Use Test Lab: select <strong>Calibration + retention - 210 s</strong>, choose <strong>Adaptive - applied-DAC weighted</strong>, enable the frozen comparison and click <strong>Run experiment</strong>. Results appear after calculation.</p>
<img src="parameters.png" alt="Charge/discharge gain and offset fitting, then retention through changed demand and dropouts">
<p>Each run continues one plant, PI and learner for 210 s: 60 s calibration, 40 s idle, 15 s near-budget demand, 20 s random motion, 20 s accelerate/brake, 15 s full-noise idle, 10 s energy dropout, 10 s combined dropout, then 20 s repeated calibration motion. Component intrinsics stay constant. Referee energy and capacitor voltage are never reset between stages. The matched frozen comparator has identical exogenous waveforms and calibration, but stops parameter updates after 60 s.</p>
<h2>Calibration and final coefficients</h2>'''+fit+'''
<p>Nominal injected gains: 1.06/0.94; offsets: +0.45/-0.35 A. Larger-tolerance stress: 1.12/0.88 and +0.8/-0.7 A. Map RMS error evaluates the forward affine map on a fixed +/-2..8 A grid. It is not buffer tracking error or measured current. Two nominal noise seeds are reported separately; no statistical confidence intervals are inferred.</p>
<h2>Do later waveforms disturb the learned values?</h2><img src="retention.png" alt="Maximum parameter displacement after calibration compared with frozen coefficients">'''+retention+'''
<p>Displacement is relative to the last pre-60 s map, using every 100 Hz trace row; full-rate fitting and protection checks run at the physics step. A moving coefficient is not necessarily degradation: the larger-tolerance run is still converging, so inspect map error alongside displacement. Pure off-time does not add information or cause forgetting. Known on/off intervals can contribute to an observation spanning multiple pulses.</p>
<p>Acceptance limits: calibration and subsequent map RMS error below 0.15 A, at least 12 qualified windows in each direction during calibration, nominal post-calibration gain movement below 0.01 and offset movement below 0.1 A, fixed parameters while feedback is stale, and no voltage-blocked switching beyond the existing minimum-ON dwell. These are explicit engineering limits, not confidence bounds. The larger-tolerance case is evaluated for map accuracy rather than forced to stop refining its gains.</p>
<h2>Limits</h2><p>The 30 J direction gate has been removed. Original low-power bursts intentionally cycle through a wider energy band, and physical storage limits still prevent regulation. Normal voltage/source shutdown retains SCV2 minimum-ON dwell; fault/UVLO bypass it. Uncertainty settings are heuristic assumptions, including current-limit, timing and switching margins. Unknown analog nonlinearities, reference/load sensor bias and incorrect delay assumptions can still bias the effective map. Non-forgetting evidence favors static calibration retention and slows response to genuine later hardware drift. The MCU fast ISR is unchanged. Firmware now calls the extracted common slow policy with legacy margins selected; PI and learning still run only in the controller simulator.</p>
<p><a href="validation.json">Acceptance checks and numeric audit</a> Â· <a href="audit.csv">Audit CSV</a> Â· <a href="visual_spec.json">Figure specification</a> Â· <a href="parameters.svg">Parameter vector plot</a> Â· <a href="retention.svg">Retention vector plot</a> Â· <a href="catalog_smoke/report.html">26-case execution smoke</a></p>
<p>Per-run directories contain full trajectories, learning events, exact manifests, checkpoints and resumable controller state.</p>''',encoding='utf-8')
    print(json.dumps(report,indent=2),flush=True)
    if not report['all_passed']: raise SystemExit('Weighted validation failed')


if __name__=='__main__': main()
