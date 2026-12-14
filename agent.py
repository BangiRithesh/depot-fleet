"""Independent ROS controller, with peer auctions and continuous local planning."""
import json
import sys
from math import atan2, cos, dist, hypot, pi, sin

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String

from fleet import JOBS, PICK, ROBOTS, SPEED, cbs, destination, winner
from display import Display
from tracking import Tracker


def wrap(a):
    return atan2(sin(a), cos(a))


class Agent(Node):
    def __init__(self, i):
        name = f'amr{i+1}'
        super().__init__(name)
        self.i = i
        self.mode, self.job = 'idle', -1
        self.tracker = Tracker(self, i)
        self.display = Display(self)
        self.finished = False
        self.aligning = False
        self.belt, self.peers, self.bids = {}, {}, {}
        self.claimed = set()
        self.sent = -1.
        self.cmd = self.create_publisher(Twist, f'/{name}/cmd_vel', 5)
        self.peer = self.create_publisher(String, '/fleet/peers', 30)
        self.deck = self.create_publisher(String, '/transfer', 5)
        self.create_subscription(String, '/fleet/peers', self.receive, 50)
        self.create_subscription(String, '/belt', self.station, 5)
        self.create_timer(.04, self.control)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def station(self, msg):
        self.belt = json.loads(msg.data)
        self.tracker.stamps['belt'] = self.now()

    def receive(self, msg):
        state = json.loads(msg.data)
        self.peers[state['id']] = state
        if state['mode'] == 'collect':
            self.claimed.add(state['job'])
        if state['ready'] >= 0:
            key = state['ready'], state['epoch']
            self.bids.setdefault(key, {}).setdefault(state['id'], state['bid'])

    def auction(self, now, p):
        job, epoch = self.belt['ready'], self.belt['epoch']
        if now-self.sent >= .075:
            bid = dist(p, PICK) if self.mode == 'idle' else None
            state = dict(id=self.i, t=now, p=p, mode=self.mode, job=self.job,
                         ready=job, epoch=epoch, bid=bid)
            self.peer.publish(String(data=json.dumps(state)))
            self.sent = now
        if job >= 0 and job not in self.claimed:
            for key in ((job, epoch-1), (job, epoch)):
                bids = self.bids.get(key, {})
                if len(bids) == len(ROBOTS) and winner(bids) is not None:
                    self.claimed.add(job)
                    if winner(bids) == self.i and self.mode == 'idle':
                        self.mode, self.job = 'collect', job
                        self.get_logger().info(f'Collecting carton {job+1} from {p}')
                    break

    def send(self, v=0., w=0.):
        msg = Twist()
        msg.linear.x, msg.angular.z = v, w
        self.cmd.publish(msg)

    def dock(self):
        # Both ends of the roller deck can discharge. Reverse out of pickup.
        desired = pi if self.mode in ('collect', 'deliver') else self.tracker.angle
        error = wrap(desired-self.tracker.angle)
        if abs(error) > .035:
            self.send(0., max(-1.8, min(1.8, 4.*error)))
            return
        self.send()
        if abs(self.tracker.speed) > .04 or abs(self.tracker.gyro) > .09:
            return
        if self.mode == 'return':
            self.mode, self.job = 'idle', -1
            self.get_logger().info(f'Back at home {self.tracker.position}')
        elif self.mode == 'collect' and self.belt['carried'].get(str(self.job)) == self.i:
            self.mode = 'deliver'
            self.get_logger().info(f'Delivering carton {self.job+1} to {destination(self.i, self.mode, self.job)}')
        elif self.mode == 'deliver' and self.job in self.belt['done']:
            self.mode = 'return'
        else:
            self.deck.publish(String(data=json.dumps([self.i, self.job, self.mode])))

    def control(self):
        now = self.now()
        tr = self.tracker
        if not tr.mapped or len(tr.stamps) < 5 or now-min(tr.stamps.values()) > .9:
            self.send()
            if now > 4:
                self.get_logger().warning(f'Waiting for SLAM and sensors: {list(tr.stamps)}',
                                          throttle_duration_sec=5)
            return
        p = tr.position
        self.auction(now, p)
        if len(self.peers) < len(ROBOTS) or any(now-s['t'] > .65 for s in self.peers.values()):
            self.send()
            return
        states = [self.peers[i] for i in ROBOTS]
        states[self.i] = dict(p=p, mode=self.mode, job=self.job)
        if self.mode == 'idle':
            self.display.draw(p, p, (0., 0.))
            self.send()
            if not self.finished and len(self.belt['done']) == JOBS and all(s['mode']=='idle' for s in states):
                self.get_logger().info('COMPLETE: all cartons delivered and fleet home')
                self.finished = True
            return
        if self.i in self.belt.get('docked', []):
            self.send()
            self.display.draw(p, p, (0., 0.))
            return
        goal = destination(self.i, self.mode, self.job)
        d = dist(p, goal)
        # Don't alternate between alignment and translation on millimetre scan jitter.
        self.aligning = d < (.06 if self.aligning else .033)
        if self.aligning:
            self.display.draw(p, goal, (0., 0.))
            self.dock()
            return
        vx, vy = cbs(states, tr.blocked)[self.i]
        self.display.draw(p, goal, (vx, vy))
        if hypot(vx, vy) < 1e-5:
            self.send()
            return
        reverse = self.mode == 'deliver'
        theta = atan2(vy, vx)
        error = wrap(theta-tr.angle + (pi if reverse else 0.))
        # Heading-dependent speed gives a continuous arc on small course changes.
        speed = min(SPEED, 2.2*d)*max(0., cos(error))**4
        for i, state in enumerate(states):
            if i != self.i:
                delta = np.subtract(state['p'], p)
                if delta @ [cos(theta), sin(theta)] > 0:
                    speed = min(speed, max(0., (dist(p, state['p'])-1.18)*2.8))
        ahead = tr.points @ [cos(theta), sin(theta)]
        side = tr.points @ [-sin(theta), cos(theta)]
        near = ahead[(ahead > 0.) & (abs(side) < .40)]
        if len(near):
            speed = min(speed, max(0., (min(near)-.61)*1.8))
        self.send(float(-speed if reverse else speed), max(-1.85, min(1.85, 4.2*error)))


if __name__ == '__main__':
    rclpy.init()
    try:
        rclpy.spin(Agent(int(sys.argv[1])))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
