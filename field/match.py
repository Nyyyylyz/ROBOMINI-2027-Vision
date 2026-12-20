"""Local ROBOMINI field host. The external referee owns the lights and score.
The controller runs in the C++ camera process and sees only pixels and feedback.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import random
import subprocess
import sys
import tempfile
from datetime import datetime

if sys.flags.isolated:
    sys.path.insert(0, str(Path(__file__).resolve().parent))

from robomini_rules import geometry as geo
from robomini_rules.rune_state_machine import RuneStateMachine, MODES, SMALL, BIG, FIXED

ROOT = Path(__file__).resolve().parents[1]
FPS = 30
PLANE = abs(geo.RUNES['blue']['launcher_xy'][1] - geo.RUNES['blue']['axis'][1])
REACH = geo.TARGET_PLATE_SIZE / 2 + geo.BALL_RADIUS
START_OFFSET = 0.095 + 0.025
HUB = geo.AXIS_HEIGHT - (geo.TABLE_Z + 0.185)


class Field:
    def __init__(self, seed=2027, side='blue', practice=0, fire=True):
        self.seed, self.side, self.practice, self.fire = seed, side, practice, fire
        self.sm = RuneStateMachine(auto_advance=False, require_direct=True,
                                   rng=random.Random(seed), target_base_angles=geo.base_angles_rad(side))
        if practice:
            self.sm.set_mode(MODES[practice - 1], now=0.)
        self.frame = 0
        self.start = self.phase = self.yaw = self.pitch = 0.
        self.last_shot = self.last_event = -5.
        self.ball = self.finish = None
        self.event = 0
        self.done = False
        self.sx = self.sz = self.distance = 0.
        self.events = []
        self.next_switch = 3.
        self.record('start')

    @property
    def time(self):
        return self.frame / FPS

    def record(self, kind, **details):
        self.events.append(dict(time=round(self.time, 5), mode=self.sm.mode, event=kind,
                                pending=self.sm.pending, active=self.sm.stage_hits, score=self.sm.score,
                                **details))

    def rotation(self, now):
        elapsed = now - self.start
        if self.sm.mode == SMALL:
            return self.phase + math.pi / 3 * elapsed
        if self.sm.mode == BIG:
            a, w = self.sm.a, self.sm.omega
            return self.phase + (2.09 - a) * elapsed + a / w * (1 - math.cos(w * elapsed))
        return self.phase

    def angles(self, now):
        # X points to the camera's right. The red launcher faces the opposite way.
        world = geo.target_angles(self.side, self.rotation(now))
        return world if self.side == 'blue' else [math.pi - a for a in world]

    def tick(self, now):
        if self.sm.mode == FIXED or self.sm.stage_completed or self.sm.stage_hits == 4:
            return  # With one remaining plate there is no alternative to switch to.
        result = self.sm.tick(now)
        if result.switched:
            self.next_switch = now + 3.
            self.event, self.last_event = 3, now
            self.record('switch', old=result.old_pending)

    def resolve(self):
        arrival, x, z, name = self.ball
        self.ball = None
        self.tick(arrival)
        # Check the actual center at plane crossing, not the center at launch time.
        gaps = [math.hypot(x - geo.TARGET_RADIUS * math.cos(a), z - HUB - geo.TARGET_RADIUS * math.sin(a))
                for a in self.angles(arrival)]
        closest = min(range(5), key=gaps.__getitem__)
        before = self.sm.pending
        self.distance = gaps[before] if before is not None else min(gaps)
        self.sx, self.sz = x, z
        valid, reason = False, 'outside'
        if gaps[closest] <= REACH:
            hit = self.sm.on_hit(closest, ball=name, speed=geo.BALL_SPEED_DEFAULT,
                                 direct=True, stamp=arrival, now=arrival)
            valid, reason = hit.valid, hit.reason
        self.event, self.last_event = (1 if valid else 2), arrival
        self.record('hit' if valid else 'miss', target=before, nearest=closest, reason=reason,
                    arrival=round(arrival, 6), offset_mm=round(1000 * self.distance, 3))
        if valid:
            self.next_switch = arrival + 3.
        if self.sm.stage_completed:
            self.finish = arrival
            self.record('complete', counts=list(self.sm.mode_hits))

    def advance(self, cmd_yaw, cmd_pitch, ready):
        t = self.time
        if self.fire and ready and not self.ball and self.sm.accepting_hits and t - self.last_shot >= .50:
            # The launch starts at the measured gimbal angle, never the desired angle.
            self.last_shot = t
            name = str(self.sm.balls_fired + 1)
            self.sm.on_shot(ball=name, now=t)
            length = PLANE / (math.cos(self.yaw) * math.cos(self.pitch))
            duration = (length - START_OFFSET) / geo.BALL_SPEED_DEFAULT
            self.ball = (t + duration, -PLANE * math.tan(self.yaw),
                         length * math.sin(self.pitch) - geo.GRAVITY * duration ** 2 / 2, name)
            self.record('shot', ball=name)
        self.yaw += max(-math.pi/FPS, min(math.pi/FPS, cmd_yaw - self.yaw))
        rate = math.radians(120) / FPS
        self.pitch += max(-rate, min(rate, cmd_pitch - self.pitch))
        self.frame += 1
        if self.ball and self.time >= self.ball[0]:
            self.resolve()
        self.tick(self.time)
        if self.finish is not None and self.time - self.finish >= 0.85:
            if self.practice or self.sm.mode == BIG:
                self.done = True
            else:
                self.phase = self.rotation(self.time)
                self.start = self.time
                self.sm.advance(now=self.time)
                self.finish = None
                self.next_switch = self.time + 3.
                self.record('start', a=self.sm.a, omega=self.sm.omega)

    def packet(self):
        timer = -1. if self.sm.mode == FIXED or self.sm.stage_hits >= 4 else self.next_switch - self.time
        flight = (self.time-self.last_shot)/(self.ball[0]-self.last_shot) if self.ball else -1.
        data = [self.frame, self.seed, int(self.side == 'red'), self.practice, self.sm.stage,
                int(self.fire), int(self.done), self.sm.score, self.sm.balls_fired,
                self.yaw, self.pitch, geo.BALL_SPEED_DEFAULT, max(-1., timer), flight,
                self.event if self.time-self.last_event < .45 else 0, self.sx, self.sz, self.distance,
                *self.sm.mode_hits, *self.angles(self.time), *self.sm.lights()]
        return ' '.join(map(str, data)) + '\n'

    def summary(self):
        return dict(source='local-openCV-not-gazebo', referee='robomini_sim 7cb6561', seed=self.seed,
                    side=self.side, practice=self.practice, elapsed=round(self.time, 3),
                    complete=self.done, mode_hits=list(self.sm.mode_hits), shots=self.sm.balls_fired,
                    game_points=self.sm.score, events=self.events)


def run(args):
    runs = ROOT / 'runs'
    runs.mkdir(exist_ok=True)
    prefix = datetime.now().strftime('%Y%m%d_%H%M%S_') + args.side + '_'
    path = Path(tempfile.mkdtemp(prefix=prefix, dir=runs))
    launch = [str(args.exe.resolve())]
    if args.headless:
        launch.append('--headless')
    if args.video:
        launch.append('--video')
    field = Field(args.seed, args.side, args.practice, not args.hold)
    with subprocess.Popen(launch, cwd=path, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          text=True, encoding='ascii', bufsize=1) as client, (path/'telemetry.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow('run frame mode time_s actual_yaw_rad actual_pitch_rad valid ready goal_yaw_rad goal_pitch_rad omega_rad_s depth_m rms_px shots score turn_yaw_deg turn_pitch_deg camera_x_m camera_y_m rvec_x rvec_y rvec_z'.split())
        run_no = 1
        try:
            while True:
                client.stdin.write(field.packet())
                client.stdin.flush()
                response = client.stdout.readline().strip().split()
                if len(response) != 15:
                    raise RuntimeError('Invalid response from vision client: ' + repr(response))
                action, valid, ready, yaw, pitch, omega, depth, rms, dy, dp, *pose = map(float, response)
                if not all(map(math.isfinite, (yaw, pitch, omega, depth, rms, dy, dp, *pose))):
                    raise ValueError('Invalid feedback')
                turn = [math.degrees(dy), math.degrees(dp)] if valid else ['', '']
                writer.writerow([run_no,field.frame,field.sm.mode,round(field.time,5),field.yaw,field.pitch,
                                 int(valid),int(ready),yaw,pitch,omega,depth,rms,field.sm.balls_fired,field.sm.score,
                                 *turn, *(pose if depth>0 else ['']*5)])
                if action == 8 or (field.done and args.headless) or (args.headless and field.time >= args.limit):
                    break
                if action in (1,2,3,4,5,6,9):
                    (path/f'run{run_no}.json').write_text(json.dumps(field.summary(),indent=2))
                    side = ('red' if field.side == 'blue' else 'blue') if action == 6 else field.side
                    practice = int(action-1) if action <= 5 else field.practice
                    run_no += 1
                    field = Field(field.seed+1, side, practice, field.fire)
                    continue
                if action == 7:
                    field.fire = not field.fire
                if not field.done:
                    field.advance(yaw,pitch,valid and ready)
        finally:
            client.stdin.close()
            (path/'result.json').write_text(json.dumps(field.summary(),indent=2))
        if client.wait(timeout=12) != 0:
            raise RuntimeError('Vision process exited with error')
    result = field.summary()
    result.pop('events')
    print(path.name, json.dumps(result), flush=True)
    return 2 if args.headless and not args.hold and not field.done else 0


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=2027)
    parser.add_argument('--side', choices=['blue','red'], default='blue')
    parser.add_argument('--practice', type=int, choices=range(5), default=0)
    parser.add_argument('--exe', type=Path, default=ROOT/'build'/'dawn_field.exe')
    parser.add_argument('--limit', type=float, default=90.)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--hold', action='store_true')
    parser.add_argument('--video', action='store_true')
    sys.exit(run(parser.parse_args()))
