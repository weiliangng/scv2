"""Calibrate, then change loads without resetting controller, plant or learner.

Each sequence is one continuous simulation. The comparator freezes learning
after the first 60 s; its physical demand/noise remain identical. Assumed plant
intrinsics are constant across stages, including the stress waveforms.
"""
import argparse
from dataclasses import asdict, replace
import json
from pathlib import Path
import time

import numpy as np
from matrix import catalog
from scv2_sim.model import Config, PowerDisturbance, source_manifest
from scv2_sim.run import simulate, write_csv

HERE=Path(__file__).resolve().parent
from scv2_sim.experiments import STAGES, Sequence, score

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed',type=int,default=7)
    parser.add_argument('--freeze',action='store_true')
    parser.add_argument('--observer',choices=['strict','weighted'],default='weighted')
    parser.add_argument('--larger-tolerance',action='store_true')
    parser.add_argument('--output',type=Path,default=HERE/'results/scv2_policy')
    args=parser.parse_args()
    label=f"{args.observer}_seed{args.seed}"+('_larger' if args.larger_tolerance else '')+('_frozen' if args.freeze else '_online')
    out=args.output/label; out.mkdir(parents=True,exist_ok=True)
    sequence=Sequence(args.seed)
    cfg=Config(**{**catalog()['base'],'duration':sequence.duration,'initial_vcap':20.,
                  'seed':args.seed,'learning_observer':args.observer,'dropout_start':1e6,'dropout_end':1e6+1,
                  'learning_stop_s':60. if args.freeze else None})
    if args.larger_tolerance: cfg=replace(cfg,gains=(1.12,.88),offsets=(.8,-.7))
    (out/'manifest.json').write_text(json.dumps(dict(config=asdict(cfg),stages=sequence.stages,
        source=source_manifest(),
        scope='Continuous plant/controller/learner across all stages; constant intrinsics. Affine-map truth is evaluator only.'),indent=2))
    current_stage=-1
    def progress(row):
        nonlocal current_stage
        i=next(i for i,s in enumerate(sequence.stages) if s['start_s']<=row['time_s']<s['end_s'])
        if i!=current_stage:
            current_stage=i; print(label,sequence.stages[i]['label'],row['time_s'],flush=True)
    start=time.perf_counter()
    rows,events,summary=simulate(cfg,'adaptive',on_row=progress,disturbance_override=sequence)
    write_csv(out/'trajectory.csv',rows); write_csv(out/'learning.csv',events)
    checkpoints=score(rows,sequence.stages,cfg.gains,cfg.offsets)
    write_csv(out/'checkpoints.csv',checkpoints)
    (out/'checkpoints.json').write_text(json.dumps(checkpoints,indent=2))
    (out/'summary.json').write_text(json.dumps(summary,indent=2))
    print(label,'complete',round(time.perf_counter()-start,1),'s wall',flush=True)


if __name__=='__main__': main()
