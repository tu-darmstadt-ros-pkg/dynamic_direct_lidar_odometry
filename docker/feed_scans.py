#!/usr/bin/env python3
"""Feed every scan of a DOALS bag to the DDLO odometry node, one at a time.

The next scan is sent only after the node has published the pose and the submap of the
previous one, so nothing is dropped on a slow machine.

DDLO needs a row-major cloud whose columns are azimuths (paper, Sec. IV-B). The DOALS clouds are
column-major and staggered: the rings of one measurement column look at azimuths up to 6 degrees
apart, as in the Ouster OS1 Gen 1. LAYOUT selects the conversion:
  clockwise   (default) row-major, destaggered, azimuth order of a real Ouster, which
              DetectionModule::projectResiduals assumes
  recorded    row-major, destaggered, counter-clockwise as the simulated sensor
  transposed  row-major only, still staggered

usage: feed_scans.py <bag> <out_dir>
Writes <out_dir>/scans.npz: stamps, ground-truth poses, estimated poses, the point order and,
per scan, the points inside the evaluation range.
"""
import os
import pathlib
import sys
import threading
import time

import numpy as np
import rosbag
import rospy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import PointCloud2

CLOUD_TOPIC = "/os1_cloud_node/points"
POSE_TOPIC = "T_map_os1_sensor"     # published without a leading slash
ROWS, COLS = 64, 2048
MAX_RANGE = 25.0    # evaluation range of the paper, Sec. IV-C
TIMEOUT = 120.0     # seconds to wait for one scan
LAYOUT = os.environ.get("LAYOUT", "clockwise")


class Feeder:
    """Publish scans and wait for the answer of the odometry node."""

    def __init__(self):
        self.cond = threading.Condition()
        self.poses = {}
        self.submaps = set()
        self.pub = rospy.Publisher(CLOUD_TOPIC, PointCloud2, queue_size=5)
        rospy.Subscriber("/ddlo/pose", PoseStamped, self.on_pose, queue_size=100)
        rospy.Subscriber("/ddlo/active_submap", PointCloud2, self.on_submap, queue_size=100)

    def on_pose(self, msg):
        """Store the estimated pose of a scan."""
        pos, rot = msg.pose.position, msg.pose.orientation
        with self.cond:
            self.poses[msg.header.stamp.to_nsec()] = (pos.x, pos.y, pos.z, rot.x, rot.y, rot.z, rot.w)
            self.cond.notify_all()

    def on_submap(self, msg):
        """The submap is the last thing the node publishes for a scan."""
        with self.cond:
            self.submaps.add(msg.header.stamp.to_nsec())
            self.cond.notify_all()

    def send(self, msg, wait):
        """Publish one scan and wait until it has been processed."""
        stamp = msg.header.stamp.to_nsec()
        self.pub.publish(msg)
        if not wait:
            time.sleep(3.0)
            return
        with self.cond:
            if not self.cond.wait_for(lambda: stamp in self.poses and stamp in self.submaps, TIMEOUT):
                raise SystemExit(f"[feed] no answer for the scan at {stamp} ns")
        time.sleep(0.02)    # let the detached status thread of the node finish


def read_xyz(msg):
    """Return the raw point records and the coordinates of a cloud."""
    if msg.width * msg.height != ROWS * COLS:
        raise SystemExit(f"[feed] unexpected cloud size {msg.width} x {msg.height}")
    points = np.frombuffer(msg.data, np.uint8).reshape(-1, msg.point_step)
    offsets = {field.name: field.offset for field in msg.fields}
    return points, np.stack([points[:, offsets[a]:offsets[a] + 4].copy().view("<f4")[:, 0]
                             for a in "xyz"], 1).astype(float)


def point_order(xyz):
    """Return, for every row-major position, the index of its point in the DOALS cloud."""
    order = np.arange(ROWS * COLS).reshape(COLS, ROWS).T
    if LAYOUT == "transposed":
        return order.ravel()
    # Azimuth of every point in columns, minus its column number: constant along a ring
    columns = np.arctan2(xyz[:, 1], xyz[:, 0])[order] * COLS / (2 * np.pi) - np.arange(COLS)
    valid = np.linalg.norm(xyz, axis=1)[order] > 0
    phase = np.exp(2j * np.pi * columns / COLS)
    shifts = np.full(ROWS, np.nan)
    for row in range(ROWS):
        if valid[row].any():
            shifts[row] = np.angle(phase[row, valid[row]].mean()) * COLS / (2 * np.pi)
    relative = (shifts + COLS / 2) % COLS       # the first column looks at -180 degrees
    relative[relative > COLS / 2] -= COLS
    # The pattern repeats every four rings; use it for rings without any return
    pattern = np.array([np.nanmedian(relative[k::4]) for k in range(4)])
    print("[feed] azimuth offset of the rings in columns:", pattern.round(2), "largest deviation",
          np.nanmax(np.abs(relative - np.tile(pattern, ROWS // 4))).round(2), flush=True)
    for row in range(ROWS):
        order[row] = np.roll(order[row], int(round(pattern[row % 4])))
    if LAYOUT == "clockwise":
        order = order[:, ::-1]
    return order.ravel()


def reorder(msg, points, order):
    """Return the cloud in the new point order."""
    return PointCloud2(header=msg.header, height=ROWS, width=COLS, fields=msg.fields,
                       is_bigendian=msg.is_bigendian, point_step=msg.point_step,
                       row_step=msg.point_step * COLS, data=points[order].tobytes(),
                       is_dense=msg.is_dense)


def interpolate(truth, stamps):
    """Ground-truth poses at the scan stamps (positions linear, nearest rotation)."""
    times = np.array(sorted(truth))
    poses = np.array([truth[t] for t in times])
    stamps = np.array(stamps)
    result = poses[np.abs(times[None] - stamps[:, None]).argmin(1)]
    for axis in range(3):
        result[:, axis] = np.interp(stamps, times, poses[:, axis])
    result[(stamps < times[0]) | (stamps > times[-1])] = np.nan
    return result


def main():
    """Feed the whole bag."""
    if LAYOUT not in ("clockwise", "recorded", "transposed"):
        raise SystemExit(f"[feed] unknown LAYOUT {LAYOUT}")
    bag_path, out_dir = sys.argv[1], pathlib.Path(sys.argv[2])
    rospy.init_node("feeder")
    feeder = Feeder()
    deadline = time.time() + 60
    while feeder.pub.get_num_connections() < 1:
        if time.time() > deadline:
            raise SystemExit("[feed] the odometry node did not start")
        time.sleep(0.2)
    time.sleep(2.0)

    truth, stamps, near, order = {}, [], [], None
    start = time.time()
    with rosbag.Bag(bag_path) as bag:
        total = bag.get_message_count(CLOUD_TOPIC)
        for topic, msg, _ in bag.read_messages(topics=[CLOUD_TOPIC, POSE_TOPIC]):
            if topic == POSE_TOPIC:
                pos, rot = msg.transform.translation, msg.transform.rotation
                truth[msg.header.stamp.to_nsec()] = (pos.x, pos.y, pos.z, rot.x, rot.y, rot.z, rot.w)
                continue
            points, xyz = read_xyz(msg)
            if order is None:
                order = point_order(xyz)
            cloud, ranges = reorder(msg, points, order), np.linalg.norm(xyz[order], axis=1)
            # The node uses the first scan to initialise and the second as first target:
            # neither gets a pose.
            feeder.send(cloud, wait=len(stamps) >= 2)
            stamps.append(msg.header.stamp.to_nsec())
            near.append(np.packbits((ranges > 0) & (ranges <= MAX_RANGE)))
            if len(stamps) % 200 == 0 or len(stamps) == total:
                print(f"[feed] {len(stamps)}/{total} scans sent, {len(feeder.poses)} poses received, "
                      f"{time.time() - start:.0f} s", flush=True)

    missing = (np.nan,) * 7
    np.savez(out_dir / "scans.npz", stamps=np.array(stamps),
             truth=interpolate(truth, stamps), order=order,
             estimate=np.array([feeder.poses.get(s, missing) for s in stamps]),
             near=np.array(near))
    if len(stamps) != total or len(feeder.poses) != total - 2:
        raise SystemExit("[feed] scans were lost")


if __name__ == "__main__":
    main()
