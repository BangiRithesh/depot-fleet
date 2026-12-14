"""Roller conveyor and deck simulation. Accepts transfers, never assigns work."""
import json
import sys
from math import atan2, cos, dist, sin

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from nav_msgs.msg import Odometry
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import String

from scenario import cart_pose, on_deck, traffic, transfer
from fleet import BAYS, DECK, JOBS, PICK, ROBOTS, bay


def yaw(q):
    return atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))


class Station(Node):
    def __init__(self):
        super().__init__('roller_station')
        self.service = self.create_client(SetEntityPose, '/world/depot/set_pose')
        self.pub = self.create_publisher(String, '/belt', 10)
        self.create_subscription(String, '/transfer', self.request, 20)
        self.poses, self.pending, self.confirmed = {}, {}, {}
        self.opened = 0.
        self.tracks = traffic(int(sys.argv[1]))
        self.next_cart = 0.
        for i in ROBOTS:
            self.create_subscription(Odometry, f'/amr{i+1}/fix',
                                     lambda msg, i=i: self.track(i, msg.pose.pose), 5)
        self.carriers, self.done, self.active = {}, [], {}
        self.head, self.shift, self.ready = 0, 0., -1
        self.last = None
        self.create_timer(.04, self.tick)

    def track(self, i, pose):
        self.poses[i] = (pose.position.x, pose.position.y, yaw(pose.orientation))

    def request(self, msg):
        i, job, action = json.loads(msg.data)
        if i not in self.poses or job in self.active or not 0 <= job < JOBS:
            return
        load = action == 'collect'
        if load:
            if job != self.ready or i in self.carriers.values():
                return
        elif action != 'deliver' or self.carriers.get(job) != i:
            return
        x, y, angle = self.poses[i]
        if dist((x, y), PICK if load else bay(job)) > .075:
            return
        if cos(angle) > -.998:
            return
        if load:
            self.ready = -1
        self.active[job] = (i, load, self.poses[i], 0.)

    def move(self, job, target):
        """Wait for Gazebo acknowledgement before completing a handoff."""
        fixture = isinstance(job, str)
        name = job if fixture else f'box{job}'
        if job in self.pending:
            future, sent = self.pending[job]
            if not future.done():
                return False
            del self.pending[job]
            if future.result().success:
                self.confirmed[job] = sent
            else:
                self.get_logger().error(f'Pose rejected for {name}', throttle_duration_sec=2)
        if target == self.confirmed.get(job):
            return True
        req = SetEntityPose.Request()
        req.entity.name, req.entity.type = name, req.entity.MODEL
        x, y, angle = target
        req.pose.position.x, req.pose.position.y, req.pose.position.z = x, y, 0. if fixture else DECK
        req.pose.orientation.z, req.pose.orientation.w = sin(angle/2), cos(angle/2)
        self.pending[job] = self.service.call_async(req), target
        return False

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self):
        if not self.service.service_is_ready() or len(self.poses) != len(ROBOTS):
            return
        now = self.now()
        dt = min(.1, now - (self.last or now))
        self.last = now
        if now >= self.next_cart:
            for k, track in enumerate(self.tracks):
                self.move(f'cart{k}', cart_pose(track, now))
            self.next_cart = now + .075
        if self.head < JOBS and self.head not in self.active:
            stop = .30 + .52*self.head
            self.shift = min(stop, self.shift + dt*.36)
            for j in range(self.head, JOBS):
                ok = self.move(j, (PICK[0]-1.2 - .52*j + self.shift, 0., 0.))
                if ok and j == self.head and self.shift == stop and self.ready != j:
                    self.opened = now
                    self.ready = j
        for j, i in self.carriers.items():
            if j not in self.active:
                self.move(j, on_deck(self.poses[i]))
        for j, (i, load, dock, elapsed) in list(self.active.items()):
            # Slow down with the pose service instead of skipping past the rollers.
            plate = 'slide0' if load else f'slide{1+j%len(BAYS)}'
            if all(k not in self.pending or self.pending[k][0].done() for k in (j, plate)):
                elapsed += min(.05, dt)
                self.active[j] = i, load, dock, elapsed
            target, extension, finished = transfer(j, load, dock, elapsed)
            retracted = self.move(plate, extension)
            if self.move(j, target) and retracted and finished:
                del self.active[j]
                if load:
                    self.carriers[j] = i
                    self.head += 1
                else:
                    del self.carriers[j]
                    self.done.append(j)
                self.get_logger().info(f'AMR {i+1} {"loaded" if load else "delivered"} box {j+1}')
        self.pub.publish(String(data=json.dumps(
            dict(ready=self.ready, epoch=int((now-self.opened)/1.5), carried=self.carriers, done=self.done,
                 docked=[a[0] for a in self.active.values()]))))


if __name__ == '__main__':
    rclpy.init()
    try:
        rclpy.spin(Station())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
