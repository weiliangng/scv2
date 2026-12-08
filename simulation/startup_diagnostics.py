"""Repeat the startup experiment with read-only rejection instrumentation."""
import json
from collections import Counter
from pathlib import Path

import numpy as np
from scv2_sim import run
from matrix import configurations
from scv2_sim.model import Learner


def main():
    reasons=Counter()
    class DiagnosticLearner(Learner):
        def observe(self,time,energy,totals):
            if self.anchor is not None:
                t0,e0,s0=self.anchor
                if time-t0>=self.cfg.window-1e-8:
                    delta=totals-s0
                    if delta[5]>1e-8: reasons['contains_invalid_operation']+=1
                    if not (2<min(e0,energy) and max(e0,energy)<self.cfg.buffer_capacity-2): reasons['clipped_energy_endpoint']+=1
                    if sum(delta[2*d+1]>1e-6 for d in (0,1))!=1: reasons['not_single_direction']+=1
            return super().observe(time,energy,totals)
    run.Learner=DiagnosticLearner
    _,cfg=next(configurations(['startup_reversals']))
    rows,events,summary=run.simulate(cfg,'adaptive')
    # Same row-level invalid criteria; counts overlap and 100 Hz rows can miss
    # shorter events. Exact window invalidity above uses integrated full-rate state.
    frames=Counter()
    for r in rows:
        if not r['swen']: frames['switching_off']+=1
        if r['limited']: frames['current_or_hardware_limited']+=1
        if r['received_buffer_J']<=2 or r['received_buffer_J']>=58: frames['clipped_energy']+=1
        if not r['energy_allowed']: frames['energy_gate_closed']+=1
    report=dict(window_rejection_reasons=dict(reasons),sampled_frame_conditions=dict(frames),
                frame_count=len(rows),accepted_windows=summary['accepted_windows'],
                rejected_windows=summary['rejected_windows'],
                interpretation='Window counts use exact full-rate integrals; frame counts are overlapping 100 Hz diagnostics and can miss brief events.')
    path=Path(__file__).parent/'results/startup_reversals/rejection_diagnostics.json'
    path.write_text(json.dumps(report,indent=2)); print(json.dumps(report),flush=True)


if __name__=='__main__': main()
