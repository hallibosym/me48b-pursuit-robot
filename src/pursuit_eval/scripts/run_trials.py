#!/usr/bin/env python3
"""Batch-run experiments headless (several in parallel, isolated by ROS_DOMAIN_ID / GZ_PARTITION).

  python3 src/pursuit_eval/scripts/run_trials.py --exp tracking --runs 5 --parallel 3
  experiments: tracking | nocams | mission | mission_nocams | lowlight  (see EXPERIMENTS)
Logs go to results/runs/<exp>/run_<k>/ ; analyse with analyze.py.
"""
import argparse
import os
import signal
import subprocess
import sys
import time

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
START_NODES = ['ne_2', 'sw_3', 'se_2', 'nw_2', 'ne_3', 'se_3', 'sw_2', 'nw_3', 'c_e', 'ne_1']

EXPERIMENTS = {
    # follow-only runs: tracking accuracy (all estimators side by side) + re-acquisition with cameras
    'tracking': dict(fire='false', use_security='true', duration=240, person_mode='random'),
    # same seeds, building cameras disabled -> re-acquisition baseline
    'nocams': dict(fire='false', use_security='false', duration=240, person_mode='random'),
    # full mission: person starts hidden in a room, robot must find, follow and tag it
    'mission': dict(fire='true', use_security='true', duration=300, mission_timeout=300, person_mode='random',
                    hidden_start=True),
    'mission_nocams': dict(fire='true', use_security='false', duration=300, mission_timeout=300,
                           person_mode='random', hidden_start=True),
    # dark building: RGB colour detection fails, thermal + LiDAR must carry the track
    'lowlight': dict(fire='false', use_security='true', duration=240, person_mode='random', lowlight='true'),
}


def kill_partition(part):
    """Kill leftover processes (gz sim, nodes) started with GZ_PARTITION=<part>."""
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            with open(f'/proc/{pid}/environ', 'rb') as f:
                if f'GZ_PARTITION={part}'.encode() + b'\0' in f.read() + b'\0':
                    os.kill(int(pid), signal.SIGKILL)
        except (OSError, ProcessLookupError):
            pass


def launch_args(exp, k, out):
    e = EXPERIMENTS[exp]
    a = {'fire': e['fire'], 'use_security': e['use_security'], 'duration': str(e['duration']),
         'person_mode': e['person_mode'], 'seed': str(k + 1), 'log_dir': out,
         'mission_timeout': str(e.get('mission_timeout', 1000)), 'lowlight': e.get('lowlight', 'false')}
    if e.get('hidden_start'):
        a['person_start'] = START_NODES[k % len(START_NODES)]
    return [f'{key}:={val}' for key, val in a.items()]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--exp', required=True, nargs='+')
    ap.add_argument('--runs', type=int, default=5)
    ap.add_argument('--first', type=int, default=0)
    ap.add_argument('--parallel', type=int, default=3)
    ap.add_argument('--domain-base', type=int, default=60)
    args = ap.parse_args()

    queue = [(exp, k) for exp in args.exp for k in range(args.first, args.first + args.runs)]
    running = {}  # slot -> (proc, out, t0, timeout, exp, k)
    env0 = dict(os.environ)
    setup = f'source /opt/ros/jazzy/setup.bash && source {REPO}/install/setup.bash'
    while queue or running:
        for slot in range(args.parallel):
            if slot in running or not queue:
                continue
            exp, k = queue.pop(0)
            out = os.path.join(REPO, 'results', 'runs', exp, f'run_{k}')
            subprocess.run(['rm', '-rf', out])
            os.makedirs(out, exist_ok=True)
            env = dict(env0, ROS_DOMAIN_ID=str(args.domain_base + slot), GZ_PARTITION=f'trial{slot}')
            cmd = f'{setup} && exec ros2 launch pursuit_bringup demo.launch.py ' + ' '.join(launch_args(exp, k, out))
            logf = open(os.path.join(out, 'launch.log'), 'w')
            p = subprocess.Popen(['bash', '-c', cmd], env=env, stdout=logf, stderr=subprocess.STDOUT,
                                 start_new_session=True)
            timeout = EXPERIMENTS[exp]['duration'] + 120
            running[slot] = (p, out, time.time(), timeout, exp, k)
            print(f'[slot {slot}] start {exp} run {k}', flush=True)
            time.sleep(5)
        for slot, (p, out, t0, timeout, exp, k) in list(running.items()):
            done = os.path.exists(os.path.join(out, 'DONE'))
            if done or p.poll() is not None or time.time() - t0 > timeout:
                status = 'done' if done else ('exited' if p.poll() is not None else 'TIMEOUT')
                try:
                    os.killpg(p.pid, signal.SIGINT)
                    p.wait(timeout=20)
                except Exception:  # noqa: BLE001
                    pass
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except Exception:  # noqa: BLE001
                    pass
                # make sure no gz server of this partition survives
                kill_partition(f'trial{slot}')
                print(f'[slot {slot}] {exp} run {k}: {status} after {time.time() - t0:.0f}s', flush=True)
                del running[slot]
        time.sleep(2)


if __name__ == '__main__':
    sys.exit(main())
