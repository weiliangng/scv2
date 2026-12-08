"""Run a selected load/noise matrix; all controller runs use matching seeded inputs."""
import argparse
import csv
from dataclasses import asdict
import fnmatch
import html
import json
from pathlib import Path
import time

import numpy as np
from scv2_sim.model import Config, PowerDisturbance
from scv2_sim.run import simulate, write_csv

HERE=Path(__file__).resolve().parent


def catalog():
    return json.loads((HERE/'scv2_sim/load_cases.json').read_text(encoding='utf-8'))


def configurations(patterns=('*',),seeds=(7,),duration=None,smoke=False,overrides=None):
    data=catalog()
    for case in data['cases']:
        if not any(fnmatch.fnmatchcase(case['id'],p) for p in patterns): continue
        for seed in seeds:
            values={**data['base'],**case['overrides'],**(overrides or {}),'seed':seed}
            if duration is not None: values['duration']=duration
            if smoke:
                values.update(duration=.5,idle_seconds=0)
                if 'dropout_start' in case['overrides']: values.update(dropout_start=.05,dropout_end=.5)
            yield case,Config(**values)


def signal_metrics(c):
    d=PowerDisturbance(c)
    active=np.mod(d.times,c.idle_seconds+c.active_seconds)>=c.idle_seconds
    return {'base_min_W':float(d.base.min()),'base_max_W':float(d.base.max()),
            'max_slew_W_s':float(np.max(abs(np.diff(d.base)))/c.dt) if len(d.base)>1 else 0,
            'physical_peak_W':float(abs(d.physical).max()),'sensor_peak_W':float(abs(d.measurement).max()),
            'physical_rms_W':float(np.sqrt(np.mean(d.physical**2))),
            'sensor_rms_W':float(np.sqrt(np.mean(d.measurement**2))),
            'active_s':float(active.sum()*c.dt)}


def write_report(out,rows,signals_only,smoke):
    columns=['case','seed','duration_s']+(['base_min_W','base_max_W','max_slew_W_s','physical_peak_W','sensor_peak_W','active_s'] if signals_only else
        ['mode','mean_buffer_J','buffer_rmse_J','switching_on_s','windows_charge','windows_discharge'])
    labels={'case':'Case','seed':'Seed','duration_s':'Duration (s)','mode':'Controller','base_min_W':'Base min (W)','base_max_W':'Base max (W)','max_slew_W_s':'Slew (W/s)','physical_peak_W':'Load noise peak (W)','sensor_peak_W':'Sensor noise peak (W)','active_s':'Active time (s)','buffer_empty_s':'Empty buffer (s)','source_setpoint_rmse_when_unlimited_W':'Tracking RMSE (W, unlimited)','windows_charge':'Charge windows','windows_discharge':'Discharge windows','mean_buffer_J':'Mean buffer (J)','controllable_energy_rmse_J':'Active target RMSE (J)','pi_active_s':'PI active (s)','voltage_blocked_s':'Voltage blocked (s)'}
    body=[]
    labels.update(buffer_rmse_J='Overall target RMSE (J)',switching_on_s='Switching on (s)')
    for row in rows:
        values=[]
        for key in columns:
            value=row[key]
            if value is None: value='N/A'
            values.append(html.escape(f'{value:.2f}' if isinstance(value,float) else str(value)))
        body.append('<tr>'+''.join('<td>'+v+'</td>' for v in values)+'</tr>')
    note='Signal-generation validation only; no controller performance is evaluated.' if signals_only else 'Compare overall target RMSE alongside switching duration and accepted learning windows. Threshold/burst control deliberately permits idle excursions. Active-only PI RMSE excludes burst/off/blocked/limited operation and remains in CSV/JSON alongside availability, burst duration and learning metrics. Buffer values use the ideal power-balance bucket, not a biased reference readout. Each saved config records the activation policy. Seeds are separate realizations, not confidence intervals.'
    if smoke: note+=' SMOKE RUN: 0.5 s with idle disabled; this checks execution, not convergence or normal duty-cycle performance.'
    (out/'report.html').write_text('''<!doctype html><meta charset="utf-8"><title>SCV2 load matrix</title>
<style>body{font:15px system-ui;margin:35px auto;max-width:1250px;padding:0 15px;color:#222}table{border-collapse:collapse;width:100%}th,td{padding:8px;text-align:right;border-bottom:1px solid #ddd}th:first-child,td:first-child{text-align:left}th{position:sticky;top:0;background:white}</style>
<h1>SCV2 load and noise combinations</h1><p>Nominal envelope: -100 to 300 W, 2000 W/s slew and 10 Hz target-filter corner. Noise is added independently to physical demand and sensing; stress overrides are explicit in each saved configuration.</p><p>'''+html.escape(note)+'</p><table><tr>'+''.join('<th>'+html.escape(labels[c])+'</th>' for c in columns)+'</tr>'+''.join(body)+'</table>',encoding='utf-8')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--list',action='store_true')
    p.add_argument('--cases',nargs='+',default=['*'],help='Case IDs or quoted wildcard patterns')
    p.add_argument('--modes',nargs='+',choices=['legacy','pi','adaptive'],default=['legacy','pi','adaptive'])
    p.add_argument('--seeds',nargs='+',type=int,default=[7])
    p.add_argument('--duration',type=float,help='Explicit duration override; short runs may omit rare activity')
    p.add_argument('--signals-only',action='store_true')
    p.add_argument('--smoke',action='store_true')
    p.add_argument('--overrides',type=Path,help='JSON configuration overrides applied to every selected case')
    p.add_argument('--save-traces',action='store_true')
    p.add_argument('--output',type=Path,default=HERE/'results'/'load_matrix')
    args=p.parse_args()
    if args.list:
        for case in catalog()['cases']: print(case['id']+': '+case['label'])
        return
    overrides=json.loads(args.overrides.read_text(encoding='utf-8')) if args.overrides else None
    jobs=list(configurations(args.cases,args.seeds,args.duration,args.smoke,overrides))
    if not jobs: p.error('No case matched --cases')
    args.output.mkdir(parents=True,exist_ok=True); rows=[]; manifest=[]
    for index,(case,cfg) in enumerate(jobs,1):
        print(f"[{index}/{len(jobs)}] {case['id']} seed={cfg.seed}",flush=True)
        entry={'case':case['id'],'label':case['label'],'config':asdict(cfg)}; manifest.append(entry)
        stem=f"{case['id']}_seed{cfg.seed}"
        (args.output/(stem+'_config.json')).write_text(json.dumps(entry,indent=2))
        if args.signals_only:
            rows.append({'case':case['id'],'seed':cfg.seed,'duration_s':cfg.duration,**signal_metrics(cfg)})
        else:
            for mode in args.modes:
                start=time.perf_counter(); trace,events,summary=simulate(cfg,mode)
                rows.append({'case':case['id'],'seed':cfg.seed,'duration_s':cfg.duration,'mode':mode,
                             'target_energy_J':cfg.target_energy,'mean_buffer_J':summary['mean_buffer_J'],
                             'activation_policy':summary['activation_policy'],'buffer_rmse_J':summary['buffer_rmse_J'],
                             'energy_wait_s':summary['energy_wait_s'],'burst_s':summary['burst_s'],'switching_edges':summary['switching_edges'],
                             'controllable_energy_rmse_J':summary['controllable_energy_rmse_J'],
                             'pi_active_s':summary['pi_active_s'],'voltage_blocked_s':summary['voltage_blocked_s'],
                             'switching_on_s':summary['switching_on_s'],
                             'switching_while_voltage_blocked_s':summary['switching_while_voltage_blocked_s'],
                             'buffer_empty_s':summary['buffer_empty_s'],
                             'source_setpoint_rmse_when_unlimited_W':summary['source_setpoint_rmse_when_unlimited_W'],
                             'windows_charge':summary['accepted_windows'][0],'windows_discharge':summary['accepted_windows'][1],
                             'wall_s':time.perf_counter()-start})
                (args.output/(stem+'_'+mode+'_summary.json')).write_text(json.dumps(summary,indent=2))
                if args.save_traces: write_csv(args.output/(stem+'_'+mode+'.csv'),trace)
        write_csv(args.output/'summary.csv',rows)
    (args.output/'manifest.json').write_text(json.dumps({'smoke':args.smoke,'signals_only':args.signals_only,'jobs':manifest},indent=2))
    write_report(args.output,rows,args.signals_only,args.smoke)
    print('Report:',args.output/'report.html',flush=True)


if __name__=='__main__': main()
