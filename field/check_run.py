"""Cross-check one headless local run; never treat it as a Gazebo result."""
import csv
import json
import math
from pathlib import Path
import sys


def check(folder):
    data = json.loads((folder / 'result.json').read_text(encoding='utf-8'))
    with (folder / 'telemetry.csv').open(newline='', encoding='utf-8') as stream:
        frames = list(csv.DictReader(stream))
    events = data['events']
    modes = ['fixed', 'random_fixed', 'small', 'big']
    if data['source'] != 'local-openCV-not-gazebo' or data['practice'] or not data['complete']:
        raise ValueError('Expected one complete local four-stage run')
    if not frames or any(int(row['frame']) != i or row['run'] != '1' for i, row in enumerate(frames)):
        raise ValueError('Missing or reordered frames, or a manual restart')
    if [e['mode'] for e in events if e['event'] == 'complete'] != modes:
        raise ValueError('Stage sequence mismatch')
    shots = [e for e in events if e['event'] == 'shot']
    if data['shots'] != len(shots) or int(frames[-1]['shots']) != len(shots):
        raise ValueError('Shot count mismatch')
    for shot in shots:
        row = frames[round(shot['time'] * 30)]
        if row['valid'] != '1' or row['ready'] != '1' or row['mode'] != shot['mode']:
            raise ValueError('Shot without valid tracking at ' + str(shot['time']))
    for row in frames:
        pair = [row['turn_yaw_deg'], row['turn_pitch_deg']]
        if row['valid'] == '1':
            if not all(math.isfinite(float(x)) for x in pair) or not 0 < float(row['depth_m']) <= 12:
                raise ValueError('Missing angle or pose in frame ' + row['frame'])
        elif any(pair) or row['ready'] == '1':
            raise ValueError('Invalid tracking must not yield a turn or ready flag')
    score = 0
    for i, mode in enumerate(modes):
        hits = [e for e in events if e['mode'] == mode and e['event'] == 'hit']
        if sorted(e['target'] for e in hits) != list(range(5)) or data['mode_hits'][i] != len(hits):
            raise ValueError('Missing or repeated target: ' + mode)
        if any(e['nearest'] != e['target'] or not 0 <= e['offset_mm'] <= 117.5 for e in hits):
            raise ValueError('Inconsistent local impact: ' + mode)
        score += len(hits) * (30 + 10*i)
    if score != data['game_points'] or score != int(frames[-1]['score']):
        raise ValueError('Score mismatch')
    return data


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit('Usage: python field/check_run.py RUN_DIRECTORY [...]')
    for arg in sys.argv[1:]:
        run = check(Path(arg))
        print('Local only:', run['side'], run['seed'], run['mode_hits'], 'shots:', run['shots'])
