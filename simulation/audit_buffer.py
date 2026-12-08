"""Full-duration adaptive buffer audit; never replaces depletion with a plot floor."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import asdict, replace
import json
from pathlib import Path

from matrix import configurations
from scv2_sim.experiments import run_experiment
from scv2_sim.model import source_manifest
from scv2_sim.run import simulate, write_csv


def evaluate(job):
    name, cfg, retention = job
    if retention:
        rows, events, summary, _ = run_experiment(cfg, 'adaptive', 'retention')
    else:
        rows, events, summary = simulate(cfg, 'adaptive')
    return name, cfg, rows, events, summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workers', type=int, default=3)
    parser.add_argument('--cases', nargs='+', default=['*'])
    parser.add_argument('--output', type=Path, default=Path(__file__).parent/'results/buffer_audit')
    args = parser.parse_args()
    jobs = [(case['id'], replace(cfg, learning_observer='weighted'), False)
            for case, cfg in configurations(args.cases)]
    startup = next(configurations(['startup_reversals']))[1]
    jobs.append(('retention', replace(startup, duration=210, learning_observer='weighted'), True))
    args.output.mkdir(parents=True, exist_ok=True)
    reports = []
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        futures = [pool.submit(evaluate, j) for j in jobs]
        for future in as_completed(futures):
            name, cfg, rows, events, summary = future.result()
            folder = args.output/name
            folder.mkdir(exist_ok=True)
            write_csv(folder/'trajectory.csv', rows)
            (folder/'summary.json').write_text(json.dumps(summary, indent=2))
            (folder/'config.json').write_text(json.dumps(asdict(cfg), indent=2))
            record = dict(case=name, duration_s=cfg.duration,
                **{k:summary[k] for k in ('minimum_buffer_J', 'minimum_referee_buffer_J',
                    'buffer_empty_s', 'referee_buffer_empty_s', 'first_buffer_zero_s',
                    'first_referee_buffer_zero_s', 'buffer_never_zero', 'first_depletion')})
            reports.append(record)
            print(json.dumps(record), flush=True)
            (args.output/'audit.json').write_text(json.dumps(dict(
                source=source_manifest(), runs=reports,
                all_never_zero=all(r['buffer_never_zero'] for r in reports)), indent=2))
    write_csv(args.output/'audit.csv', reports)


if __name__ == '__main__':
    main()
