"""Simulation-only motion. Agents have no access to the cart trajectories."""
from math import atan2, cos, dist, pi, sin
from random import Random

from fleet import PICK, bay

ROLL_SPEED = .48
TURN_TIME = 4.
CART_WIDTH = .8
SLIDE_TIME = .48


def traffic(seed):
    rng = Random(seed)
    # Separate transverse aisles, clear of the queue, homes and docking aprons.
    return [(x+rng.uniform(-.85, .85), y+rng.uniform(-.45, .45),
             rng.uniform(.65, 1.05), rng.uniform(.19, .28), rng.uniform(0, 2*pi))
            for x, y in [(-5., 1.55), (.1, -2.6), (4.9, .15)]]


def cart_pose(track, time):
    x, y, amplitude, frequency, phase = track
    return x, y+amplitude*sin(frequency*time+phase), 0.


def on_deck(pose):
    x, y, heading = pose
    # A west-facing robot receives the carton at yaw zero.
    return x, y, atan2(-sin(heading), -cos(heading))


def slide_pose(point, tip=.65):
    # The inner edge of a 26 cm retractable plate slides out of the belt housing.
    x, y = point
    sign = -1 if point == PICK else 1
    return x+sign*(tip+.13), y, 0.


def transfer(job, loading, dock, elapsed):
    """Smooth, level roller motion with a full inspection turn at pickup."""
    x, y, yaw = on_deck(dock)
    a, b = (PICK[0]-.9, 0.) if loading else (bay(job)[0]+1.45-.55*(job//3), bay(job)[1])
    duration = dist((x, y), (a, b)) / ROLL_SPEED
    roll = max(0., elapsed-SLIDE_TIME)
    t = .5-.5*cos(pi*min(1., roll/duration))
    spin = min(1., max(0., (roll-duration)/TURN_TIME)) if loading else 0.
    u = t if loading else 1.-t
    point = PICK if loading else bay(job)
    sign = -1 if loading else 1
    # Reach just short of the near roller even with a small docking error.
    edge = .475+sign*(x-point[0])+.25*abs(sin(yaw))
    finish = duration + (TURN_TIME if loading else 0.)
    extension = min(1., elapsed/SLIDE_TIME, max(0., 1.-(roll-finish)/SLIDE_TIME))
    plate = slide_pose(point, .65-(.65-edge)*extension)
    return ((a+(x-a)*u, b+(y-b)*u, yaw*u+pi*(1.-cos(pi*spin))),
            plate, elapsed >= finish + 2*SLIDE_TIME)
