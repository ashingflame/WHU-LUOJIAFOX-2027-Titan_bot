"""Offline DM status conversion for the arm's per-node SWD survey slots."""
import csv
from pathlib import Path

TABLE = Path(__file__).resolve().parents[1] / 'docs' / '六轴对照.csv'


def load_profiles():
    with TABLE.open(encoding='utf-8-sig', newline='') as f:
        rows = list(csv.DictReader(f))
    profiles = {}
    for row in rows:
        node = int(row['实际电机ID'])
        if node in profiles or node != int(row['车载节点ID']) or row['控制模式'] != 'MIT':
            raise ValueError('Unexpected motor mapping')
        limits = tuple(float(row[k]) for k in ('PMAX_rad', 'VMAX_rad_s', 'TMAX_Nm'))
        if not all(0 < limit < float('inf') for limit in limits):
            raise ValueError('Invalid feedback range')
        profiles[node] = (int(row['反馈帧ID'], 0), limits)
    if set(profiles) != set(range(1, 7)):
        raise ValueError('Incomplete motor table')
    return profiles


def decode(profiles, node, slot):
    """Use the requested node matched by D0[3:0], never the shared CAN ID alone."""
    feedback, count, status, pos, vel, torque, mos, rotor = slot
    expected, limits = profiles[node]
    if feedback != expected or not 1 <= count <= 3 or not 0 <= status <= 15:
        raise ValueError(f'Node {node}: invalid reply metadata')
    values = []
    for raw, maximum, limit in zip((pos, vel, torque), (65535, 4095, 4095), limits):
        if not 0 <= raw <= maximum:
            raise ValueError(f'Node {node}: invalid raw data')
        values.append(limit * (2 * raw / maximum - 1))
    return tuple(values)
