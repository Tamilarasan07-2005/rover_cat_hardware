#!/usr/bin/env python3
"""Run the full mission in Gazebo several times and score it with gz_evaluator.py.

  source install/setup.bash
  python3 run_trials.py --out /tmp/trials --trials 0:3 1:5 2:11 --duration 600
      each trial is LAYOUT:SPAWN_SEED  (layout 0 = the original world, N = random_world.py --seed N)
      or LAYOUT:x,y,yaw_deg for a fixed start pose

Every trial: random_world.py -> sim.launch.py (headless, random legal start pose from the seed,
autonomy on, no viewer window) + a separate bridge for Gazebo's ground-truth poses that only the
evaluator listens to.  Results: <out>/<trial>/summary.json, series.json, map.json and the logs.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))


def run_trial(a, layout, spawn, outdir):
    os.makedirs(outdir, exist_ok=True)
    world = os.path.join(outdir, 'world.sdf')
    cmd = [sys.executable, os.path.join(HERE, 'random_world.py'), '--out', world]
    cmd += ['--original'] if layout == 0 else ['--seed', str(layout)]
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    truth = os.path.join(outdir, 'world.truth.json')
    launch = ['ros2', 'launch', 'rover_cat_autonomy', 'sim.launch.py', 'headless:=true', 'viewer:=false',
              'autonomy:=true', 'world:=' + world]
    if isinstance(spawn, tuple):           # explicit start pose (x, y, yaw_deg), e.g. to repeat another run
        launch += ['x:=%.3f' % spawn[0], 'y:=%.3f' % spawn[1], 'yaw:=%.4f' % math.radians(spawn[2])]
    else:
        launch += ['seed:=%d' % spawn, 'swing_safe:=true']
    if a.urdf:
        launch.append('urdf:=' + a.urdf)
    logs = [open(os.path.join(outdir, n), 'w') for n in ('launch.log', 'gt_bridge.log', 'evaluator.log')]
    # each trial gets its own Gazebo transport partition and ROS domain, so trials can run side by side
    env = dict(os.environ, IGN_PARTITION='trial_%d_%s' % (a.domain, os.path.basename(outdir)),
               GZ_PARTITION='trial_%d_%s' % (a.domain, os.path.basename(outdir)), ROS_DOMAIN_ID=str(a.domain))
    procs = []
    try:
        procs.append(subprocess.Popen(launch, stdout=logs[0], stderr=subprocess.STDOUT, start_new_session=True,
                                      env=env))
        # ground truth for the evaluator only (remapped away from anything the autonomy subscribes to)
        procs.append(subprocess.Popen(
            ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
             '/world/caterpillar_arena/dynamic_pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
             '--ros-args', '-r', '/world/caterpillar_arena/dynamic_pose/info:=/gt/poses',
             '-r', '__node:=gt_bridge_eval_only'],
            stdout=logs[1], stderr=subprocess.STDOUT, start_new_session=True, env=env))
        ev = subprocess.Popen([sys.executable, os.path.join(HERE, 'gz_evaluator.py'), '--truth', truth,
                               '--out', outdir, '--duration', str(a.duration)],
                              stdout=logs[2], stderr=subprocess.STDOUT, start_new_session=True, env=env)
        procs.append(ev)
        t0 = time.time()
        while ev.poll() is None:
            time.sleep(2.0)
            if time.time() - t0 > a.wall_timeout:
                ev.send_signal(signal.SIGINT)
                ev.wait(30)
                break
    finally:
        for p in procs:
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        time.sleep(5)
        for p in procs:
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
        # Gazebo's server can outlive the launch group: kill whatever still uses this trial's partition
        subprocess.run(['pkill', '-9', '-f', 'world:=' + world], check=False)
        subprocess.run(['pkill', '-9', '-f', world], check=False)
        time.sleep(2)
        for f in logs:
            f.close()
    sp = os.path.join(outdir, 'summary.json')
    return json.load(open(sp)) if os.path.exists(sp) else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--trials', nargs='+', default=['0:3'])
    ap.add_argument('--duration', type=float, default=600.0, help='simulated seconds per trial')
    ap.add_argument('--wall_timeout', type=float, default=3600.0)
    ap.add_argument('--urdf', default='')
    ap.add_argument('--domain', type=int, default=int(os.environ.get('ROS_DOMAIN_ID', '42')))
    a = ap.parse_args()
    rows = []
    for tr in a.trials:
        lay, sp = tr.split(':')
        layout = int(lay)
        if ',' in sp:
            spawn = tuple(float(v) for v in sp.split(','))
            name = 'L%d_P%s' % (layout, '_'.join('%g' % v for v in spawn))
        else:
            spawn = int(sp)
            name = 'L%d_S%d' % (layout, spawn)
        t0 = time.time()
        s = run_trial(a, layout, spawn, os.path.join(a.out, name))
        if s is None:
            print('%s: no summary' % name, flush=True)
            continue
        rows.append((name, s))
        print('%s: %.0f s sim in %.0f s wall | cycles %d | contacts %s | pose err mean %.3f p95 %.3f max %.3f m | yaw max %.1f deg'
              % (name, s['sim_duration'], time.time() - t0, s['cycles_completed'], s['contacts'] or 0,
                 s['pose_err_mean'] or -1, s['pose_err_p95'] or -1, s['pose_err_max'] or -1,
                 s['yaw_err_max_deg'] or -1), flush=True)
    json.dump({n: s for n, s in rows}, open(os.path.join(a.out, 'all_summaries.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
