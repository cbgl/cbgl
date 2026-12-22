#!/usr/bin/env python3
"""
Prepare the CSAL experiment of the CBGL paper (IROS 2024, Sec. V-A).

Data by the author, Alexandros Filotheou:
* the recording rb1.bag, "CSAL 2D LIDAR recording for CBGL (IROS 2024)",
  doi:10.5281/zenodo.25522842, licence CC BY 4.0 (downloaded here);
* the map csal.pgm and the 6669 true poses, from the author's zip (already in
  the image).

The script downloads the bag unless CSAL_BAG or DATA_DIR already has it, checks
its md5, reads it without ROS 1 and pairs every true pose with a scan. The pose
file carries no time stamps, but its lines are the /amcl_pose messages of the
bag from the second one on, and each of those carries the stamp of one scan.
/amcl_pose is the pose of base_footprint, not of the sensor; the sensor's place
on the robot is read from /tf_static. The pairing is checked by casting rays
from some true poses on the map and comparing them with the recorded ranges,
for the poses read as robot poses and, for comparison, as sensor poses.

Output: csal_pairs.npz in DATA_DIR, with every 4th ray (RAY_STEP) of the scans.

Environment variables: DATA_DIR, CSAL_BAG, CSAL_POSES, CSAL_MAP, RAY_STEP.
"""

import hashlib
import math
import os
import pathlib
import sys
import tempfile
import urllib.request

import numpy as np
from rosbags.highlevel import AnyReader

from willow_demo import cast, read_map

BAG_URL = 'https://zenodo.org/records/25522842/files/rb1.bag?download=1'
BAG_MD5 = '4eaa067cd006a016e89a3319f04a4ab8'
PAPER_DATA = '/opt/cbgl_demo/paper_data/csal'
POSES = os.environ.get('CSAL_POSES', f'{PAPER_DATA}/poses.csv')
MAP = os.environ.get('CSAL_MAP', f'{PAPER_DATA}/csal.yaml')
RAY_STEP = int(os.environ.get('RAY_STEP', '4'))
CHECKED = 100


def fetch(folder):
    """Return the path of the bag, downloaded if need be, after an md5 check."""
    bag = pathlib.Path(os.environ.get('CSAL_BAG') or folder / 'rb1.bag')
    if not bag.exists():
        print(f'[csal] downloading {BAG_URL} (218 MB)', flush=True)
        partial = bag.with_suffix('.part')
        urllib.request.urlretrieve(BAG_URL, partial)
        partial.rename(bag)
    digest = hashlib.md5(usedforsecurity=False)
    with bag.open('rb') as stream:
        while chunk := stream.read(1 << 20):
            digest.update(chunk)
    if digest.hexdigest() != BAG_MD5:
        sys.exit(f'[csal] {bag} has md5 {digest.hexdigest()}, not {BAG_MD5}')
    print(f'[csal] {bag}: md5 {BAG_MD5} is correct')
    return bag


def stamp_ns(message):
    return message.header.stamp.sec * 10 ** 9 + message.header.stamp.nanosec


def matrix(transform):
    """Return the 4x4 matrix of a geometry_msgs Transform."""
    q, t = transform.rotation, transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), t.x],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), t.y],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), t.z],
        [0, 0, 0, 1]])


def read_bag(bag):
    amcl, stamps, ranges, parents, info = [], [], [], {}, None
    with AnyReader([bag]) as reader:
        wanted = ('/amcl_pose', '/front_laser/scan', '/tf_static')
        connections = [c for c in reader.connections if c.topic in wanted]
        for connection, _, raw in reader.messages(connections):
            message = reader.deserialize(raw, connection.msgtype)
            if connection.topic == '/amcl_pose':
                pose = message.pose.pose
                amcl.append((stamp_ns(message), pose.position.x, pose.position.y,
                             2 * math.atan2(pose.orientation.z,
                                            pose.orientation.w)))
            elif connection.topic == '/tf_static':
                for item in message.transforms:
                    parents[item.child_frame_id] = (item.header.frame_id,
                                                    matrix(item.transform))
            else:
                stamps.append(stamp_ns(message))
                ranges.append(message.ranges)
                info = message
    placement, frame = np.eye(4), info.header.frame_id
    while frame != 'base_footprint':
        frame, step = parents[frame]
        placement = step @ placement
    return amcl, np.array(stamps), np.array(ranges, np.float32), info, placement


def wrap(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def main():
    folder = pathlib.Path(os.environ.get('DATA_DIR') or
                          tempfile.mkdtemp(prefix='csal_'))
    folder.mkdir(parents=True, exist_ok=True)
    amcl, stamps, ranges, info, placement = read_bag(fetch(folder))
    truth = np.loadtxt(POSES, delimiter=',', skiprows=1)[:, 1:4]
    print(f'[csal] {len(stamps)} scans of {ranges.shape[1]} rays, {len(amcl)} '
          f'/amcl_pose messages, {len(truth)} true poses')

    robot = np.array([row[1:] for row in amcl[1:]])
    if len(robot) != len(truth):
        sys.exit('[csal] the bag and the pose file do not match')
    gap = np.hypot(*(robot[:, :2] - truth[:, :2]).T)
    turn = np.abs(wrap(robot[:, 2] - truth[:, 2]))
    print(f'[csal] pose file against /amcl_pose from its second message on: '
          f'median {np.median(gap):.6f} m, max {gap.max():.4f} m; max '
          f'{turn.max():.4f} rad. So the poses are those of base_footprint')
    order = {int(stamp): index for index, stamp in enumerate(stamps)}
    index = np.array([order.get(row[0], -1) for row in amcl[1:]])
    if (index < 0).any() or len(set(index.tolist())) != len(index):
        sys.exit('[csal] some pose has no scan of its own')
    print(f'[csal] all {len(index)} poses carry the stamp of a scan of their own')

    forward = placement[0, 3]
    down = placement[2, 2] < 0
    print(f'[csal] sensor on the robot: x {forward:.3f} m, y '
          f'{placement[1, 3]:.3f} m, {"upside down" if down else "upright"}')
    rays = np.arange(0, ranges.shape[1], RAY_STEP)
    kept = ranges[index][:, rays]
    angles = info.angle_min + rays * info.angle_increment
    print(f'[csal] every {RAY_STEP}th ray kept: {len(rays)} rays, '
          f'{math.degrees(angles[-1] - angles[0]):.1f} degrees; below range_min: '
          f'{(kept < info.range_min).mean():.4f} of the readings')

    grid, resolution, _ = read_map(MAP)
    sample = np.linspace(0, len(truth) - 1, CHECKED).astype(int)
    for name, offset in (('robot', forward), ('sensor', 0.0)):
        gaps = []
        for i in sample:
            x, y, yaw = truth[i]
            seen = cast(grid == 100, resolution, x + offset * math.cos(yaw),
                        y + offset * math.sin(yaw), yaw,
                        -angles if down else angles, 30.0)
            valid = (kept[i] >= info.range_min) & (seen < 30.0)
            gaps.append(np.abs(kept[i] - seen)[valid])
        gaps = np.concatenate(gaps)
        print(f'[csal] {CHECKED} scans against rays cast on the map, poses read '
              f'as {name} poses: median |difference| {np.median(gaps):.3f} m, '
              f'mean {gaps.mean():.3f} m, {(gaps < 0.1).mean():.3f} of the rays '
              f'within 0.1 m', flush=True)

    np.savez(folder / 'csal_pairs.npz', truth=truth, ranges=kept,
             stamp_ns=stamps[index], angle_min=info.angle_min,
             angle_increment=info.angle_increment * RAY_STEP,
             range_min=info.range_min, range_max=info.range_max,
             placement=placement)
    print(f'[csal] wrote {folder / "csal_pairs.npz"}')


if __name__ == '__main__':
    main()
