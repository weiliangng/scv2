"""UVLO-only adaptive diagnostic and optional reversible EEPROM/reboot test.

Never enables switching or changes GPIO/mode requests. The existing ISR still
writes DAC values, including the temporary map while UVLO holds SWEN off. --persistence-test temporarily
sets a nonidentity learned map, saves/reboots, then restores/saves the initial
map and reboots again. Requires an ST-LINK and USB CLI on the same board.
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import time

import serial


def command(port, text, seconds=2):
    with serial.Serial(port, 115200, timeout=.05, write_timeout=1) as link:
        link.reset_input_buffer()
        link.write(('\r\n'+text+'\r\n').encode())
        end = time.monotonic()+seconds
        data = bytearray()
        while time.monotonic() < end:
            data.extend(link.read(link.in_waiting or 1))
    decoded=data.decode(errors='replace')
    Path('build/diagnostics/board-command-log.txt').open('a',encoding='utf-8').write(text+'\n'+decoded+'\n')
    return decoded


def safe(port):
    text = command(port, 'status', 2)
    assert re.search(r'UVLO lockout: 1', text), text
    assert re.search(r'Switch enable output \(SWEN\) pin: 0', text), text
    return text


def map_values(text):
    return [float(re.search(r'(?:^|\n)'+name+r'=([-\d.]+)', text, re.M)[1]) for name in
            ('gain_charge', 'offset_charge_A', 'gain_discharge', 'offset_discharge_A')]


def reset(port):
    subprocess.run(['STM32_Programmer_CLI', '-c', 'port=SWD', 'mode=NORMAL',
                    'reset=SWrst', '-rst'], check=True, capture_output=True)
    deadline = time.monotonic()+15
    while time.monotonic() < deadline:
        try:
            if 'UVLO lockout' in command(port, 'status', 2):
                return
        except serial.SerialException:
            pass
        time.sleep(.2)
    raise RuntimeError('USB CLI did not return after reset')


def save_map(port, values):
    safe(port)
    response = command(port, 'learn set '+' '.join(f'{v:.6f}' for v in values))
    assert 'err:' not in response, response
    response += command(port, 'learn save', 2)
    status = command(port, 'learn status')
    assert all(abs(a-b) < 2e-6 for a,b in zip(map_values(status), values)), status
    state = re.search(r'checkpoint: (\d+)/(\d+)/0x([0-9A-Fa-f]+)/(\d+)/(\d+)', status)
    assert state and int(state[5]) > 0 and not (int(state[3],16) & (2|8|32)), status
    return response+status


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--port', required=True)
    ap.add_argument('--persistence-test', action='store_true')
    ap.add_argument('--output', type=Path, default=Path('build/diagnostics/adaptive-live.json'))
    args = ap.parse_args()
    result = {}
    result['telemetry_off'] = command(args.port, 'telemetry off')
    result['initial_status'] = safe(args.port)
    result['initial_map'] = command(args.port, 'learn status')
    initial = map_values(result['initial_map'])
    if args.persistence_test:
        counts=re.search(r'Windows charge/discharge/accepted/rejected: (\d+)/(\d+)/(\d+)/(\d+)',result['initial_map'])
        assert counts and int(counts[3])==0, 'Persistence fixture requires an untrained board; it resets fit evidence.'
    try:
        result['diagnostic'] = command(args.port, 'diag adaptive', 3)
        assert 'C weighted learner fixture: PASS' in result['diagnostic'], result
        assert 'Numerical fixture: PASS' in result['diagnostic'], result
        if args.persistence_test:
            test = [1.02, .1, .98, -.1]
            result['test_save'] = save_map(args.port, test)
            reset(args.port)
            result['test_reboot_status'] = safe(args.port)
            result['test_reboot_map'] = command(args.port, 'learn status')
            assert all(abs(a-b)<2e-6 for a,b in zip(map_values(result['test_reboot_map']),test))
            flags = re.search(r'checkpoint: \d+/\d+/0x([0-9A-Fa-f]+)', result['test_reboot_map'])
            assert flags and int(flags[1],16)&4, result['test_reboot_map']
    finally:
        if args.persistence_test:
            result['restore_save'] = save_map(args.port, initial)
            reset(args.port)
            result['restored_map'] = command(args.port, 'learn status')
            assert all(abs(a-b)<2e-6 for a,b in zip(map_values(result['restored_map']),initial))
        result['final_status'] = safe(args.port)
        # Capture complete reported telemetry, then restore USB mirror off.
        result['telemetry'] = command(args.port, 'telemetry on', 2)
        command(args.port, 'telemetry off')
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps({k:v for k,v in result.items() if k not in ('telemetry','initial_status','final_status')},indent=2))


if __name__ == '__main__':
    main()
