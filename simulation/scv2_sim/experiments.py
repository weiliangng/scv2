"""Shared calibration/retention experiment for CLI and dashboard child process."""
from dataclasses import asdict, replace
import json
from pathlib import Path
import numpy as np
from .model import Config, PowerDisturbance
from .run import simulate

def catalog():
    return json.loads(Path(__file__).with_name('load_cases.json').read_text(encoding='utf-8'))

STAGES=[('calibration','startup_reversals',60,{}),
        ('mostly_idle','alternating_both',40,{'idle_seconds':1000}),
        ('near_budget','near_budget_both',15,{'idle_seconds':0}),
        ('random_motion','random_steps_both',20,{'idle_seconds':0}),
        ('accelerate_brake','acceleration_brake_both',20,{'idle_seconds':0}),
        ('noisy_idle','noisy_idle',15,{'idle_seconds':1000}),
        ('energy_dropout','energy_dropout',10,{'idle_seconds':0,'dropout_start':3,'dropout_end':5}),
        ('both_dropout','both_dropout',10,{'idle_seconds':0,'dropout_start':3,'dropout_end':5}),
        ('calibration_return','startup_reversals',20,{})]


class Sequence:
    def __init__(self,seed,dt=.0001,duration=None):
        data=catalog(); cases={c['id']:c for c in data['cases']}
        self.dt=dt; self.stages=[]; signals=[]; elapsed=0.
        for index,(label,case,stage_duration,overrides) in enumerate(STAGES):
            if duration is not None and elapsed>=duration: break
            stage_duration=min(stage_duration,duration-elapsed) if duration is not None else stage_duration
            values={**data['base'],**cases[case]['overrides'],**overrides,
                    'duration':stage_duration,'dt':dt,'seed':seed+index*37}
            cfg=Config(**values); d=PowerDisturbance(cfg); n=len(d.base)
            stage=dict(label=label,case=case,start_s=elapsed,end_s=elapsed+stage_duration,config=asdict(cfg))
            self.stages.append(stage); elapsed+=stage_duration
            # External availability is exogenous; no measured energy is supplied.
            energy=~((d.times>=cfg.dropout_start)&(d.times<cfg.dropout_end))
            power=energy.copy() if cfg.power_dropout else np.ones(n,dtype=bool)
            signals.append((d.base,d.physical,d.measurement,energy,power,
                getattr(d,'motion_phase',np.zeros(n,dtype=int)),
                getattr(d,'motion_direction',np.zeros(n,dtype=int))))
        columns=[np.concatenate([s[k] for s in signals]) for k in range(7)]
        self.base,self.physical,self.measurement,self.energy_available,self.power_available,self.motion_phase,self.motion_direction=columns
        # Preserve the specified envelope slew across waveform boundaries too.
        last=25.
        for k,target in enumerate(self.base):
            last+=max(-2000*dt,min(2000*dt,float(target)-last)); self.base[k]=last
        self.duration=elapsed

    def sample(self,t):
        k=min(len(self.base)-1,max(0,round(t/self.dt)))
        return 24.,float(self.base[k]+self.physical[k]),80.,bool(self.energy_available[k]),bool(self.power_available[k])


def score(rows,stages,gains=(1.06,.94),offsets=(.45,-.35)):
    result=[]
    reference=next(r for r in reversed(rows) if r['time_s']<60)
    for stage in stages:
        part=[r for r in rows if stage['start_s']<=r['time_s']<stage['end_s']]
        start,end=part[0],part[-1]
        params=['gain_pos','gain_neg','offset_pos_A','offset_neg_A']
        checkpoint={k:float(end[k]) for k in params}
        checkpoint.update(label=stage['label'],start_s=stage['start_s'],end_s=stage['end_s'],
            buffer_rmse_J=float(np.sqrt(np.mean([(r['buffer_J']-30)**2 for r in part]))),
            mean_buffer_J=float(np.mean([r['buffer_J'] for r in part])),
            charge_windows=int(end['windows_pos']),discharge_windows=int(end['windows_neg']),
            accepted_observations=int(end.get('learning_observations',0)),
            gain_drift=max(abs(end['gain_pos']-start['gain_pos']),abs(end['gain_neg']-start['gain_neg'])),
            offset_drift_A=max(abs(end['offset_pos_A']-start['offset_pos_A']),abs(end['offset_neg_A']-start['offset_neg_A'])),
            max_gain_shift_since_calibration=max(abs(r[k]-reference[k]) for r in part for k in ('gain_pos','gain_neg')),
            max_offset_shift_since_calibration_A=max(abs(r[k]-reference[k]) for r in part for k in ('offset_pos_A','offset_neg_A')))
        # Hidden truth is used only by this post-run evaluator, never the learner.
        errors=[]
        for d,(g,b) in enumerate(zip(gains,offsets)):
            currents=np.linspace(2,8,25)*(1 if d==0 else -1)
            ge=end['gain_pos' if d==0 else 'gain_neg']; be=end['offset_pos_A' if d==0 else 'offset_neg_A']
            errors.extend((ge*currents+be-(g*currents+b)).tolist())
        checkpoint['affine_map_rmse_A']=float(np.sqrt(np.mean(np.array(errors)**2)))
        result.append(checkpoint)
    return result


def run_experiment(cfg,mode,experiment=None,compare=False,on_row=None,cancelled=None,on_comparison_row=None):
    """Return online result plus optional matched frozen trajectory; no plotting."""
    sequence=Sequence(cfg.seed,cfg.dt,cfg.duration) if experiment=='retention' else None
    if sequence is not None:
        cfg=replace(cfg,dropout_start=1e6,dropout_end=1e6+1,power_dropout=False)
    result=simulate(cfg,mode,on_row=on_row,cancelled=cancelled,disturbance_override=sequence)
    rows,events,summary=result
    summary['experiment']=experiment or 'waveform'
    summary['injected_truth']=dict(gains=list(cfg.gains),offsets_A=list(cfg.offsets))
    summary['run_configuration']=asdict(cfg)
    if sequence is not None:
        summary['stages']=sequence.stages
        summary['checkpoints']=score(rows,sequence.stages,cfg.gains,cfg.offsets)
    frozen=[]
    if sequence is not None and compare and mode=='adaptive':
        if cancelled is not None and cancelled(): raise InterruptedError('Simulation stopped')
        baseline_cfg=replace(cfg,learning_stop_s=60.)
        frozen,_,baseline=simulate(baseline_cfg,mode,on_row=on_comparison_row,cancelled=cancelled,disturbance_override=sequence)
        summary['comparison_summary']=baseline
    return rows,events,summary,frozen
