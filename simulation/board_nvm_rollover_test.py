"""UVLO-only repeated checkpoint saves of the unchanged learned state.

No reset, SWD, map import, control-mode or GPIO commands. Each save must advance
exactly one generation and preserve the map/evidence. This deliberately wears
EEPROM pages; use a modest count with the DC bus off. The caller is responsible
for restoring any separately backed-up EEPROM fixture after a replay test.
"""
import argparse
import json
from pathlib import Path
import re
import time

import serial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    parser.add_argument('--count', type=int, default=20)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not 1 <= args.count <= 50:
        parser.error('count must be between 1 and 50')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    result = {'requested_saves': args.count, 'saves': []}
    raw_path = args.output.with_suffix('.serial.txt')
    with raw_path.open('wb') as raw, serial.Serial(
            args.port, 115200, timeout=.03, write_timeout=1) as link:
        def command(text, seconds=.35):
            link.write(('\r\n' + text + '\r\n').encode())
            deadline = time.monotonic() + seconds
            data = bytearray()
            while time.monotonic() < deadline:
                chunk = link.read(link.in_waiting or 1)
                raw.write(chunk)
                data.extend(chunk)
            raw.flush()
            return data.decode(errors='replace')

        def identity(text):
            values = [re.search(r'(?:^|\n)' + name + r'=([-\d.]+)', text)[1]
                      for name in ('gain_charge', 'offset_charge_A',
                                   'gain_discharge', 'offset_discharge_A')]
            counts = re.search(r'Windows charge/discharge/accepted/rejected: ([\d/]+)', text)[1]
            generation = int(re.search(r'checkpoint: \d+/\d+/0x[\dA-Fa-f]+/\d+/(\d+)', text)[1])
            return values, counts, generation

        def check_off():
            # The existing status command averages 1,000 samples with 1 ms
            # delays, so allow its measurement window to finish.
            status = command('status', 1.7)
            assert 'UVLO lockout: 1' in status, status
            assert 'Switch enable output (SWEN) pin: 0' in status, status
            return status

        command('telemetry off', .2)
        result['before_status'] = check_off()
        result['before_map'] = command('learn status')
        result['before_runtime'] = command('diag runtime', .7)
        values, counts, generation = identity(result['before_map'])
        journal = re.search(r'latest=(\d+)', result['before_runtime'])[1]
        try:
            # Exercise the normal telemetry formatter and USB stream as well.
            command('telemetry on', .2)
            for index in range(args.count):
                command('learn save', .2)
                deadline = time.monotonic() + 6
                while True:
                    text = command('learn status', .2)
                    current_values, current_counts, current_generation = identity(text)
                    assert current_values == values and current_counts == counts, text
                    if current_generation != generation or time.monotonic() >= deadline:
                        break
                assert current_generation == generation + 1, text
                generation = current_generation
                result['saves'].append({'index': index + 1, 'generation': generation})
                args.output.write_text(json.dumps(result, indent=2), encoding='utf-8')
                if (index + 1) % 5 == 0:
                    print(f'{index + 1}/{args.count} saves complete; generation {generation}', flush=True)
            result['after_status'] = check_off()
            result['after_map'] = command('learn status')
            result['after_runtime'] = command('diag runtime', 1)
            assert re.search(r'latest=(\d+)', result['after_runtime'])[1] == journal
            assert 'failed=0' in result['after_runtime']
            assert re.search(r'NVM transactions/yields/failures=\d+/\d+/0;',
                             result['after_runtime'])
            result['passed'] = True
        finally:
            try:
                command('telemetry off', .2)
            finally:
                args.output.write_text(json.dumps(result, indent=2), encoding='utf-8')
    # Raw telemetry is preserved in the serial log; keep console output useful.
    print('\n'.join(line for line in result['after_runtime'].splitlines()
                    if line.startswith(('Image tag=', '  Stack unused', '  NVM',
                                        '  Telemetry', '  ADC ISR', '  Control'))))


if __name__ == '__main__':
    main()
