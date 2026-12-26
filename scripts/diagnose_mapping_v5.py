#!/usr/bin/env python3
"""Read-only diagnosis for the first SLAM map and Frontier feasibility.

Run from a ROS2 Humble terminal after sourcing the mower workspace.
Does not publish velocity, start exploration, or change parameters.
"""
import math
import os
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from ament_index_python.packages import get_package_share_directory
from mower_exploration.frontiers import (inflated_safe, reachable_distances,
                                         frontier_mask, select_goals, to_grid)


def settings():
    cfg = dict(clearance_m=0.56, min_frontier_cells=3, min_goal_distance_m=0.85)
    try:
        import yaml
        p = os.path.join(get_package_share_directory('mower_exploration'),
                         'config', 'explorer_params.yaml')
        with open(p, encoding='utf-8') as f:
            cfg.update(yaml.safe_load(f).get('mower_frontier_explorer', {}).get('ros__parameters', {}))
    except Exception as exc:
        print('[INFO] Cannot read installed explorer YAML; using fallback parameters:', exc)
    return cfg


def main():
    rclpy.init()
    node = Node('mower_mapping_preflight')
    state = {'map': None, 'scan': None}
    qos_map = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, '/map', lambda m: state.__setitem__('map', m), qos_map)
    node.create_subscription(LaserScan, '/scan', lambda m: state.__setitem__('scan', m), qos_profile_sensor_data)
    tfbuf = Buffer()
    tflisten = TransformListener(tfbuf, node)
    print('Listening to /map, /scan and TF for up to 20 seconds ...', flush=True)
    deadline = time.monotonic() + 20.
    while time.monotonic() < deadline and (state['map'] is None or state['scan'] is None):
        rclpy.spin_once(node, timeout_sec=.25)
    try:
        m = state['map']
        if m is None:
            print('[FAIL] No /map: check /slam_toolbox, Gazebo /clock, and map topic publisher')
            return
        scan = state['scan']
        if scan is None:
            print('[FAIL] /scan not received: lidar/bridge/clock must be checked first')
        else:
            ranges = np.asarray(scan.ranges, dtype=np.float64)
            finite = ranges[np.isfinite(ranges)]
            print(f'Laser /scan: frame={scan.header.frame_id}, rays={len(ranges)}, '
                  f'finite={len(finite)}, sensor_range=[{scan.range_min:.2f}, {scan.range_max:.2f}]m')
            if len(finite):
                print(f'  finite measurements: min={float(np.min(finite)):.2f}m, '
                      f'median={float(np.median(finite)):.2f}m, max={float(np.max(finite)):.2f}m')
        info = m.info
        arr = np.asarray(m.data, dtype=np.int16).reshape((info.height, info.width))
        free = (arr >= 0) & (arr <= 15)
        occ = arr >= 65
        unknown = arr == -1
        params = settings()
        clearance = float(params['clearance_m'])
        safe = inflated_safe(arr, info.resolution, clearance)
        ft = frontier_mask(arr)
        print(f'Map /map: frame={m.header.frame_id}, size={info.width}x{info.height}, '
              f'resolution={info.resolution:.3f}m')
        print(f'  observed free={int(np.count_nonzero(free))}, '
              f'occupied={int(np.count_nonzero(occ))}, '
              f'unknown={int(np.count_nonzero(unknown))}')
        print(f'  geometrically-safe cells at clearance {clearance:.2f}m: '
              f'{int(np.count_nonzero(safe))}, raw frontier cells: {int(np.count_nonzero(ft))}')
        # TF is asynchronous: a valid map may arrive before the first TF edge.
        tf_deadline = time.monotonic() + 6.
        while time.monotonic() < tf_deadline and not tfbuf.can_transform('map', 'base_link', Time()):
            rclpy.spin_once(node, timeout_sec=.2)
        try:
            tf = tfbuf.lookup_transform('map', 'base_link', Time())
            x, y = tf.transform.translation.x, tf.transform.translation.y
            print(f'  TF map->base_link: x={x:.3f}m y={y:.3f}m')
        except Exception as exc:
            print('[FAIL] No map->base_link TF:', str(exc)[:220])
            return
        q = info.origin.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        origin = (info.origin.position.x, info.origin.position.y, yaw)
        cell = to_grid(x, y, *origin, info.resolution, info.width, info.height)
        if cell is None:
            print('[FAIL] Robot pose lies OUTSIDE /map grid. Check TF and map origin!')
            return
        gx, gy = cell
        print(f'  robot grid cell={cell}, occupancy={arr[gy,gx]}, safe={bool(safe[gy,gx])}')
        dist = reachable_distances(safe, gx, gy, max_seed_cells=max(1,int(.65 / info.resolution)))
        reach = int(np.count_nonzero(dist >= 0))
        print(f'  robot-connected safe cells: {reach}')
        if reach:
            goals = select_goals(
                arr, info.resolution, cell, origin,
                clearance_m=clearance,
                min_frontier_cells=int(params['min_frontier_cells']),
                min_goal_distance_m=float(params['min_goal_distance_m']))
            print(f'  reachable Frontier candidates: {len(goals)}')
            for a in goals[:3]:
                print(f'    goal x={a[1]:.2f}m y={a[2]:.2f}m cluster={a[3]} score={a[0]:.2f}')
            from mower_exploration.hybrid_sweep import SweepStrategy, select_gap_goals
            sweeps = SweepStrategy().choose(arr, info.resolution, cell, origin,
                      clearance_m=clearance, max_candidates=3)
            gaps = select_gap_goals(arr, info.resolution, cell, origin,
                                   clearance_m=clearance, max_candidates=2)
            print(f'  V6 scan-line candidates: {len(sweeps)}, map-derived gap candidates: {len(gaps)}')
            for a in sweeps[:2] + gaps[:2]:
                print(f'    {a[4]} x={a[1]:.2f}m y={a[2]:.2f}m score={a[0]:.2f}')
        if not np.count_nonzero(safe):
            print('[CAUSE] NO SAFE CELLS. The SLAM map does not yet contain enough coherent, '
                  'observed free space for the configured robot clearance.')
        elif not reach:
            print('[CAUSE] No robot-connected safe region. Check robot TF/location and '
                  'initial map free-space continuity, NOT robot motor or max speed.')
        elif not np.count_nonzero(ft):
            print('[CAUSE] No free/unknown boundary. Inspect map quality / LiDAR raytracing.')
        elif reach:
            print('[INFO] If candidates are zero, restrictive frontier sizing, distance, '
                  'or the map topology may be the cause. Check above counts.')
    finally:
        del tflisten
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
