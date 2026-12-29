# SPDX-License-Identifier: GPL-3.0-only
"""Decode public LTE Clock [BCCH] hex lines from a text log or observe_boot.py JSONL.
This program needs pycrate 0.8.1. No radio, serial port or network access.
"""
import argparse
import json
import re
import sys
from pathlib import Path
from pycrate_asn1dir import RRCLTE

ROW = re.compile(r'\[BCCH\] kHz=(\d+) PCI=(\d+) SFN=(\d+) sf=(\d+) SI=(\d+) HEX=([0-9A-Fa-f]+)\s*$')


def decode_line(line):
    if line.lstrip().startswith('{'):
        row = json.loads(line)
        line = row.get('line', '') if isinstance(row, dict) else ''
        if not isinstance(line, str):
            return None
    m = ROW.search(line)
    if not m:
        return None
    data = bytes.fromhex(m[6])
    if not 0 < len(data) <= 61:
        raise ValueError('invalid transport length')
    msg = RRCLTE.EUTRA_RRC_Definitions.BCCH_DL_SCH_Message
    msg.from_uper(data)
    kind = msg.get_val()['message'][1][0]
    if (m[5] == '0') != (kind == 'systemInformationBlockType1'):
        raise ValueError('unexpected message for this SI window')
    record = dict(zip(('kHz', 'PCI', 'SFN', 'sf', 'SI'), map(int, m.groups()[:5])))
    record.update(hex=data.hex(), message=msg.get_val())
    return record


def json_default(value):
    if isinstance(value, bytes):
        return {'hex': value.hex()}
    return str(value)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path)
    opt = parser.parse_args()
    received = errors = 0
    with opt.log.open(encoding='utf-8-sig', errors='replace') as lines:
        for i, line in enumerate(lines, 1):
            if '[BCCH]' not in line:
                continue
            try:
                record = decode_line(line)
                if record is None:
                    raise ValueError('incomplete BCCH line')
                print(json.dumps(record, default=json_default, indent=2))
                received += 1
            except Exception as exc:
                print(f'line {i}: {exc}', file=sys.stderr)
                errors += 1
    print(f'Decoded {received}, errors {errors}', file=sys.stderr)
    return 0 if received and not errors else 1


if __name__ == '__main__':
    sys.exit(main())
