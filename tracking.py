"""Wheel and inertial propagation, scan-based drift correction and ROS frames."""
from collections import deque
from math import atan2, cos, sin

import numpy as np
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from obstacles import blocked, observed
from fleet import HOMES, SCANNER, WALL


def yaw(q):
    return atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))


def transform(parent, child, stamp, x, y, angle=0., z=0.):
    msg = TransformStamped()
    msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, parent, child
    t = msg.transform
    t.translation.x, t.translation.y, t.translation.z = x, y, z
    t.rotation.z, t.rotation.w = sin(angle/2), cos(angle/2)
    return msg


class Tracker:
    def __init__(self, node, i):
        self.name = node.get_name()
        self.node = node
        self.home = HOMES[i]
        self.odom = np.zeros(2)
        self.offset = np.zeros(2)
        self.angle = self.speed = self.gyro = 0.
        self.previous = None
        self.samples = deque(maxlen=45)
        self.stamps = {}
        self.mapped = False
        self.occupied = np.empty((0, 2))
        self.local = self.occupied
        self.cloud = node.create_publisher(PointCloud2, f'/{self.name}/occupied', 1)
        self.points = np.empty((0, 2))
        self.tf = TransformBroadcaster(node)
        self.static = StaticTransformBroadcaster(node)
        stamp = node.get_clock().now().to_msg()
        self.static.sendTransform([
            transform('depot', self.name+'/map', stamp, *self.home),
            transform(self.name+'/base', self.name+'/laser', stamp, SCANNER, 0., z=.94)])
        for topic, kind, callback in [('wheel', Odometry, self.wheel), ('imu', Imu, self.imu),
                                      ('scan', LaserScan, self.scan), ('map', OccupancyGrid, self.grid)]:
            node.create_subscription(kind, f'/{self.name}/{topic}', callback, 5)
        node.create_subscription(TFMessage, '/tf', self.correct, 50)

    @property
    def position(self):
        return tuple(float(x) for x in self.home + self.odom + self.offset)

    def grid(self, msg):
        info = msg.info
        origin = info.origin.position
        rows, cols = np.nonzero(np.asarray(msg.data).reshape(info.height, info.width) >= 65)
        self.occupied = ((np.column_stack((cols, rows))+.5)*info.resolution
                         + [origin.x, origin.y] + self.home)
        if self.cloud.get_subscription_count():
            header = Header(frame_id='depot', stamp=msg.header.stamp)
            points = np.column_stack((self.occupied, np.zeros(len(rows)))).astype(np.float32)
            self.cloud.publish(create_cloud_xyz32(header, points))
        if not self.mapped:
            self.node.get_logger().info(f'Live SLAM map {msg.info.width} x {msg.info.height}')
        self.mapped = True

    def blocked(self, start, end):
        return blocked(self.local, start, end)

    def correct(self, msg):
        for tf in msg.transforms:
            if tf.child_frame_id == self.name+'/odom' and tf.header.frame_id == self.name+'/map':
                t = tf.transform.translation
                a = yaw(tf.transform.rotation)
                x, y = self.odom
                # Bound scan-matcher jumps. Heading comes from the simulated IMU.
                residual = [t.x+x*(cos(a)-1)-y*sin(a), t.y+y*(cos(a)-1)+x*sin(a)]
                self.offset += .15*(np.clip(residual, -.018, .018)-self.offset)
                self.stamps['slam'] = self.node.now()

    def imu(self, msg):
        self.gyro = msg.angular_velocity.z
        self.angle = yaw(msg.orientation)
        self.stamps['imu'] = self.node.now()

    def wheel(self, msg):
        self.stamps['wheel'] = self.node.now()
        self.speed = msg.twist.twist.linear.x
        p = msg.pose.pose.position
        if self.previous is not None:
            dx, dy = p.x-self.previous.x, p.y-self.previous.y
            heading = yaw(msg.pose.pose.orientation)
            travel = dx*cos(heading) + dy*sin(heading)
            self.odom += travel*np.array([cos(self.angle), sin(self.angle)])
        self.previous = p
        stamp = msg.header.stamp
        self.samples.append((stamp.sec+stamp.nanosec*1e-9, self.angle, self.odom.copy()))
        self.tf.sendTransform(transform(self.name+'/odom', self.name+'/base', msg.header.stamp,
                                        *self.odom, self.angle))

    def scan(self, msg):
        self.stamps['scan'] = self.node.now()
        if not self.samples:
            return
        stamp = msg.header.stamp
        when = stamp.sec + stamp.nanosec*1e-9
        _, angle, odom = min(self.samples, key=lambda item: abs(item[0]-when))
        origin = self.home + odom + self.offset
        self.points, self.local = observed(self.occupied, origin, angle, msg)
        # The surveyed perimeter is an absolute reference for precision transfers.
        # Only use groups of returns close to an expected wall, rejecting clutter.
        if abs(self.gyro) > .18:
            return
        for axis, wall in enumerate(WALL):
            predicted = self.home[axis]+odom[axis]+self.points[:, axis]
            delta = np.sign(predicted)*wall-predicted
            matches = delta[np.abs(delta) < .23]
            if len(matches) >= 12:
                self.odom[axis] += .65*np.median(matches)
