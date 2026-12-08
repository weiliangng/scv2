"""Isolate feedforward calibration from supervisor gating on feasible load steps.

No controller/plant changes. Exact-map seeds are an evaluator-only oracle
comparator; the running learner is frozen to avoid confounding this diagnosis.
"""
from dataclasses import asdict
import json
from pathlib import Path
import numpy as np

from scv2_sim.model import Config, source_manifest
from scv2_sim.run import simulate, write_csv


def main():
    out=Path(__file__).parent/'results/scv2_control_path';out.mkdir(exist_ok=True)
    calibrated=json.loads((Path(__file__).parent/'results/scv2_policy/weighted_seed7_online/checkpoints.json').read_text())[0]
    seeds=[('firmware_seed',(1.,1.),(0.,0.)),
           ('learned_after_60s',(calibrated['gain_pos'],calibrated['gain_neg']),(calibrated['offset_pos_A'],calibrated['offset_neg_A'])),
           ('exact_map_oracle',(1.06,.94),(.45,-.35))]
    def inputs(t):
        load=25 if t<2 else 200 if t<4 else -50 if t<6 else 150 if t<8 else 25
        return 24,load,80
    results=[]
    for policy in ('scv2',):
        for label,gains,offsets in seeds:
            cfg=Config(duration=18,dt=.0001,profile='manual',initial_vcap=20,
                       gains=(1.06,.94),offsets=(.45,-.35),adc_noise_counts=0,
                       initial_learned_gains=gains,initial_learned_offsets=offsets,
                       activation_policy=policy,learning_observer='weighted',learning_stop_s=0)
            rows,events,s=simulate(cfg,'adaptive',inputs=inputs)
            assert not events
            tail=[r for r in rows if r['time_s']>=12]
            record=dict(policy=policy,calibration=label,buffer_rmse_J=s['buffer_rmse_J'],
                tail_buffer_rmse_J=float(np.sqrt(np.mean([(r['buffer_J']-30)**2 for r in tail]))),
                minimum_buffer_J=min(r['buffer_J'] for r in rows),maximum_buffer_J=max(r['buffer_J'] for r in rows),
                switching_on_s=s['switching_on_s'],energy_wait_s=s['energy_wait_s'],voltage_blocked_s=s['voltage_blocked_s'],
                any_current_limiting=any(r['limited'] for r in rows),
                maximum_cap_voltage_V=max(r['vcap_V'] for r in rows),minimum_cap_voltage_V=min(r['vcap_V'] for r in rows),
                first_enabled_dac=next(r['dac'] for r in rows if r['swen']))
            stem=policy+'_'+label
            write_csv(out/(stem+'.csv'),rows)
            (out/(stem+'_config.json')).write_text(json.dumps(asdict(cfg),indent=2))
            results.append(record);print(json.dumps(record),flush=True)
    write_csv(out/'comparison.csv',results)
    (out/'summary.json').write_text(json.dumps(dict(results=results,source=source_manifest(),
        scope='Synthetic feasible step diagnosis with no injected measurement noise or dropouts; finite ADC/DAC quantization and plant lag remain. Oracle seed is evaluator only.'),indent=2))


if __name__=='__main__':main()
