#!/usr/bin/env python3
"""Wiring test of the four ROS nodes on a fake rclpy (no ROS install needed).

Publishes simulated /odom, /imu, colour + depth images (rendered from the
generated world) and camera_info; steps all node timers; drives a simulated
robot with whatever the mission publishes on /cmd_vel.  Checks that the nodes
talk to each other: localisation locks, the map fills, the mission leaves the
start zone, the viewer draws, the start/stop services answer.

run:  python3 test/test_nodes_fake_ros.py [--seconds 120] [--verbose]
"""
import argparse
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

import fake_ros  # noqa: E402

BUS = fake_ros.install()

from synthetic_world import load_faces, make_camera  # noqa: E402
from rover_cat_autonomy.core.arena import ArenaConfig, marker_visibility  # noqa: E402
from rover_cat_autonomy.core.geometry import T_from_se2, se2_compose  # noqa: E402
from rover_cat_autonomy.nodes import aruco_localizer, map_viewer, mission_controller, obstacle_mapper  # noqa: E402

PKG = os.path.dirname(HERE)


def stamp(t):
    ns = int(round(t * 1e9))
    return fake_ros.Time(sec=ns // 1000000000, nanosec=ns % 1000000000)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=120.0)
    ap.add_argument('--verbose', action='store_true')
    args = ap.parse_args()
    cfg_path = os.path.join(PKG, 'config', 'arena.yaml')
    fake_ros.PARAM_OVERRIDES = {
        'map_viewer': {'show_window': False, 'save_path': '/tmp/fake_ros_viewer.png'},
    }
    cfg = ArenaConfig.load(cfg_path)
    loc_node = aruco_localizer.ArucoLocalizer()
    map_node = obstacle_mapper.ObstacleMapperNode()
    mis_node = mission_controller.MissionNode()
    view_node = map_viewer.MapViewer()

    faces = load_faces(os.path.join(PKG, 'worlds', 'caterpillar_arena_aruco.sdf'))
    ccam = make_camera(faces, cfg.color_cam, 1.0)
    dscale = 0.5
    dcam = make_camera(faces, cfg.depth_cam, dscale)
    S = fake_ros.sensor_msgs

    truth = (-3.45, 1.35, -math.pi / 2)          # facing south: no marker in view at the start
    odom = (0.0, 0.0, 0.0)
    v = w = 0.0
    dt = 0.05
    t = 0.0
    last_c = last_d = -10
    seen_states = []
    ever_localized = False
    while t < args.seconds:
        t += dt
        BUS.t = t
        # plant
        tw = BUS.last.get('/cmd_vel')
        cv, cw = (tw.linear.x, tw.angular.z) if tw else (0.0, 0.0)
        v += np.clip(cv - v, -0.1, 0.1)
        w += np.clip(0.75 * cw - w, -0.15, 0.15)
        # the chassis pivots about the rotation centre (front axle), as in Gazebo - not about base_link
        rcx, rcy = cfg.robot.rotation_center_x, cfg.robot.rotation_center_y
        truth = se2_compose(se2_compose(se2_compose(truth, (rcx, rcy, 0.0)), (v * dt, 0.0, w * dt)), (-rcx, -rcy, 0.0))
        odom = se2_compose(odom, (v * dt, 0.0, cw * dt))
        # /imu
        m = S.Imu()
        m.header.stamp = stamp(t)
        m.angular_velocity.z = w
        BUS.publish('/imu', m)
        # /odom
        o = fake_ros.nav_msgs.Odometry()
        o.header.stamp = stamp(t)
        o.header.frame_id = 'odom'
        o.pose.pose.position.x, o.pose.pose.position.y = odom[0], odom[1]
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(odom[2] / 2), math.cos(odom[2] / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, cw
        BUS.publish('/odom', o)
        T = T_from_se2(truth, cfg.robot.base_height) @ cfg.T_base_optical()
        if t - last_c >= 1 / 3.0:
            last_c = t
            if any(marker_visibility(cfg, T, mk, min_px=16)[0] for mk in cfg.markers):
                rgb, _ = ccam.render(T)
                im = S.Image()
                im.header.stamp = stamp(t)
                im.height, im.width = rgb.shape[:2]
                im.encoding, im.step, im.data = 'rgb8', rgb.shape[1] * 3, rgb.tobytes()
                BUS.publish('/camera/color/image_raw', im)
        if t - last_d >= 1.0:
            last_d = t
            info = S.CameraInfo()
            info.width, info.height = dcam.w, dcam.h
            info.k = [dcam.fx, 0, dcam.cx, 0, dcam.fy, dcam.cy, 0, 0, 1]
            BUS.publish('/camera/depth/camera_info', info)
            _, depth = dcam.render(T, want_color=False)
            depth[depth > cfg.depth_cam.far] = np.inf
            im = S.Image()
            im.header.stamp = stamp(t)
            im.height, im.width = depth.shape
            im.encoding, im.step, im.data = '32FC1', depth.shape[1] * 4, depth.astype('<f4').tobytes()
            BUS.publish('/camera/depth/image_raw', im)
        BUS.step_timers(t)
        ls = BUS.last.get('/localization/status')
        if ls and json.loads(ls.data).get('localized'):
            ever_localized = True
        st = BUS.last.get('/mission/state')
        if st:
            s = json.loads(st.data)['state']
            if not seen_states or seen_states[-1] != s:
                seen_states.append(s)
                print('  %6.1fs mission state -> %s' % (t, s))

    loc = json.loads(BUS.last['/localization/status'].data)
    grid = BUS.last.get('/virtual_map')
    occ = int(np.sum(np.asarray(grid.data) >= 50)) if grid else -1
    known = int(np.sum(np.asarray(grid.data) >= 0)) if grid else -1
    err = math.hypot(loc['pose'][0] - truth[0], loc['pose'][1] - truth[1]) if loc['pose'] else None
    res_stop = BUS.services['/mission/stop'][1](None, fake_ros.Trigger.Response())
    res_start = BUS.services['/mission/start'][1](None, fake_ros.Trigger.Response())
    print('\nlocalised: %s  pose error %.3f m  fixes %d  imu %s' % (loc['localized'], err if err else -1,
                                                                    loc['n_fixes'], loc['imu']))
    print('virtual map: %d cells observed, %d obstacle cells' % (known, occ))
    print('mission states seen: %s' % seen_states)
    print('path points published: %d' % len(BUS.last['/mission/path'].poses))
    print('tf messages: %d (frames %s)' % (len(BUS.tf), sorted({(x.header.frame_id, x.child_frame_id) for x in BUS.tf})))
    print('services: stop -> %s, start -> %s' % (res_stop.message, res_start.message))
    print('viewer frame written: %s' % os.path.exists('/tmp/fake_ros_viewer.png'))
    errors = [l for n in (loc_node, map_node, mis_node, view_node) for l in n.get_logger().lines if l[0] == 'error']
    print('localised at some point: %s (sigma now %.3f m)' % (ever_localized, loc['sigma_xy']))
    ok = ever_localized and err is not None and err < 0.2 and known > 500 and 'TO_DIG' in seen_states and not errors
    print('PASS' if ok else 'FAIL %s' % errors)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
