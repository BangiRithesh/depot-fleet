"""Continuous local conflict search and the shared Depot coordinate system (metres)."""
from heapq import heappop, heappush
from itertools import combinations
from math import atan2, cos, dist, sin

WALL = (14.8, 7.2)
SCANNER = 0.
HOMES = ((-6.6, -4.9), (-4.2, 5.35), (1.8, -5.5))
PICK = (-10.4, 0.)
BAYS = ((8.2, 5.05), (8.9, -5.1), (11.95, .2))
ROBOTS = range(len(HOMES))
JOBS = 6
DECK = .505
CLEARANCE = 1.52
SPEED = 1.23


def bay(job):
    return BAYS[job % len(BAYS)]


def destination(i, mode, job):
    return {'collect': PICK, 'deliver': bay(job)}.get(mode, HOMES[i])


def winner(bids):
    available = [(bid, i) for i, bid in bids.items() if bid is not None]
    return min(available)[1] if available else None


def separation(a, b, va, vb, horizon):
    """Minimum centre separation along two simultaneous straight segments."""
    x, y = a[0]-b[0], a[1]-b[1]
    u, v = va[0]-vb[0], va[1]-vb[1]
    t = min(horizon, max(0., -(x*u+y*v)/(u*u+v*v+1e-10)))
    return ((x+t*u)**2 + (y+t*v)**2)**.5


def choices(p, goal, mode, blocked=None):
    """Ordered velocity candidates over a short continuous planning horizon."""
    d = dist(p, goal)
    if mode == 'idle' or d < .03:
        return [(0., (0., 0.))]
    theta = atan2(goal[1]-p[1], goal[0]-p[0])
    speed = min(SPEED, d/2.8)
    options = []
    for turn in (0., -.45, .45, -.86, .86, -1.32, 1.32, -1.8, 1.8):
        vx, vy = speed*cos(theta+turn), speed*sin(theta+turn)
        ex, ey = p[0]+2.8*vx, p[1]+2.8*vy
        if abs(ex) > WALL[0]-.65 or abs(ey) > WALL[1]-.65:
            continue
        if blocked and blocked(p, (ex, ey)):
            continue
        options.append((abs(turn), (vx, vy)))
    options.append((1.45, (0., 0.)))
    return sorted(options, key=lambda option: option[0])


def cbs(states, blocked=None):
    """Best-first search over velocity constraints, branching on each conflict.

    Each node excludes one more preferred velocity for one of the conflicting
    agents. The cost penalizes delaying loaded robots more than returning ones.
    """
    positions = [s['p'] for s in states]
    options = [choices(s['p'], destination(i, s['mode'], s['job']), s['mode'], blocked)
               for i, s in enumerate(states)]
    weights = [{'deliver': 2., 'collect': 1.2}.get(s['mode'], 1.) for s in states]
    initial = (0,)*len(states)
    queue, seen = [(0., initial)], {initial}
    while queue:
        _, indices = heappop(queue)
        velocities = [opts[k][1] for opts, k in zip(options, indices)]
        for i, j in combinations(range(len(states)), 2):
            a, b = positions[i], positions[j]
            if separation(a, b, velocities[i], velocities[j], 2.8) < min(CLEARANCE, dist(a, b)-.001):
                for k in (i, j):
                    if indices[k]+1 >= len(options[k]):
                        continue
                    child = indices[:k]+(indices[k]+1,)+indices[k+1:]
                    if child not in seen:
                        seen.add(child)
                        cost = sum(w*o[idx][0] for w, o, idx in zip(weights, options, child))
                        heappush(queue, (cost, child))
                break
        else:
            return velocities
    return [(0., 0.)]*len(states)
