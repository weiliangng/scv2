"""Run reproducible scenarios plus a short 1 ms / 20 us discretization comparison."""
import json
import subprocess
import sys
from dataclasses import replace
from pathlib import Path

from scv2_sim.model import Config
from scv2_sim.run import simulate

HERE=Path(__file__).resolve().parent



def write_index():
    sections=[]
    for path in sorted((HERE/'scenarios').glob('*.json')):
        config=json.loads(path.read_text(encoding='utf-8'))
        if not (config.get('load_noise_peak_W',0)>0 and config.get('measurement_noise_peak_W',0)>0): continue
        directory=HERE/'results'/path.stem
        summaries=json.loads((directory/'summary.json').read_text())
        rows=''.join('<tr><td>'+item['mode']+'</td>'+''.join(f'<td>{item[key]:.2f}</td>' for key in
            ('buffer_rmse_J','buffer_empty_s','source_setpoint_rmse_when_unlimited_W'))+'</tr>' for item in summaries)
        sections.append(f'<h2><a href="{path.stem}/report.html">{path.stem}</a></h2><table><tr><th>Controller</th><th>Target RMSE (J)</th><th>Empty buffer (s)</th><th>Unlimited tracking RMSE (W)</th></tr>{rows}</table>')
    (HERE/'results'/'index.html').write_text("""<!doctype html><meta charset="utf-8"><title>SCV2 simulation suite</title>
<style>body{font:16px system-ui;max-width:1000px;margin:40px auto;padding:0 20px;color:#222}td,th{text-align:right;padding:10px;border-bottom:1px solid #ddd}td:first-child,th:first-child{text-align:left}table{border-collapse:collapse;width:100%}a{color:#1f6f5f}h2{margin-top:35px}</style>
<h1>SCV2 control and calibration experiments</h1>
<p>Combined-noise scenarios, three controllers, identical exogenous inputs within each scenario. The firmware fast path is unchanged. The learner starts at the existing affine DAC map.</p>
<p><b>What this tests:</b> whether integrated referee-energy feedback can identify small feedforward corrections while PI regulates the buffer. Offset learning is the default; gain learning requires varying current.</p>
<p><b>What this does not establish:</b> hardware stability, unique physical component calibration, or a guaranteed fallback during missing input. The mismatch case absorbs sensor/model errors into effective coefficients. The low-capacitor and both-inputs-lost cases expose failures that calibration cannot prevent.</p>
<p>Click each scenario for trajectories, data and assumptions. Target RMSE favors the PI's configured energy target over the legacy hysteresis bands; it is not an objective-neutral winner score. Tracking RMSE excludes disabled and saturated operation. Empty-buffer time uses the hidden plant for scoring only. One seed per case, no confidence claims.</p>"""+''.join(sections)+'<p><a href="timestep_check.json">Short 1 ms versus 20 us discretization check</a></p>',encoding='utf-8')


def main():
    for path in sorted((HERE/'scenarios').glob('*.json')):
        config=json.loads(path.read_text(encoding='utf-8'))
        if not (config.get('load_noise_peak_W',0)>0 and config.get('measurement_noise_peak_W',0)>0): continue
        print('\nSCENARIO',path.stem,flush=True)
        subprocess.run([sys.executable,str(HERE/'run.py'),'--config',str(path),
                        '--output',str(HERE/'results'/path.stem)],check=True)
    # Noise-free inputs isolate discretization from different random sample counts.
    checks={}
    for mode in ('legacy','pi','adaptive'):
        c=Config(duration=3,adc_noise_counts=0,dropout_start=1.5,dropout_end=2.2)
        coarse=simulate(c,mode)[2]
        fine=simulate(replace(c,dt=.00002),mode)[2]
        keys=('mean_buffer_J','buffer_rmse_J','excess_input_energy_J')
        checks[mode]={k:{'1ms':coarse[k],'20us':fine[k],'difference':coarse[k]-fine[k]} for k in keys}
    (HERE/'results'/'timestep_check.json').write_text(json.dumps(checks,indent=2))
    write_index()
    print('Discretization comparison:',json.dumps(checks),flush=True)


if __name__=='__main__': main()
