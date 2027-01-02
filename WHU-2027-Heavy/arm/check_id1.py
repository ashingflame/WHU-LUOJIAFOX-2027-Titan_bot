"""Check a single ID1 bench trace offline. No hardware I/O.
Input CSV columns: ms,id,ext,dlc,data (one row per received status frame).
Use an isolated status-only trace, not watch.py's sampled last-frame table.
"""
import csv
import sys


def check(rows):
    states = []
    last = None
    for r in rows:
        if 'frames' in r:
            raise ValueError('sampled snapshots cannot establish a transition')
        ms = int(r['ms'])
        if last is not None and ms <= last:
            raise ValueError('need distinct increasing timestamps')
        last = ms
        data = bytes.fromhex(r['data'])
        if int(r['ext']) or int(r['id'], 0) != 0 or int(r['dlc']) != 8 or len(data) != 8:
            raise ValueError('unexpected frame in single-axis status trace')
        if data[0] & 15 != 1:
            raise ValueError('feedback from a different node')
        if data[1:3] in (b'\x00\x33', b'\x00\x55', b'\x00\xaa'):
            raise ValueError('ambiguous register reply')
        state = data[0] >> 4
        if state not in (0, 1):
            raise ValueError(f'fault status {state:X}')
        if not states or states[-1] != state:
            states.append(state)
    if states != [0, 1, 0]:
        raise ValueError(f'no complete single transition: {states}')
    return states


if __name__ == '__main__':
    with open(sys.argv[1], encoding='utf-8-sig', newline='') as f:
        try:
            print('ID1 status observed:', check(csv.DictReader(f)))
        except (KeyError, TypeError, ValueError) as err:
            sys.exit(f'NOT VERIFIED: {err}')
