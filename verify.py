"""Read-only Gazebo batch check. Start before run.py with the same GZ_PARTITION."""
from itertools import combinations, product
from math import dist, inf
from threading import Event

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

from fleet import DECK, HOMES, JOBS, ROBOTS, bay

robots = [f'amr{i+1}' for i in ROBOTS]
carts = ['cart0', 'cart1', 'cart2']
slots = {f'box{j}': (bay(j)[0]+1.45-.55*(j//3), bay(j)[1]) for j in range(JOBS)}
targets = {**slots, **dict(zip(robots, HOMES))}
finished = Event()
peer_gap = cart_gap = inf
moved = set()
first = {}
ok = False


def sample(msg):
    global peer_gap, cart_gap, ok
    if finished.is_set():
        return
    p = {q.name: (q.position.x, q.position.y) for q in msg.pose}
    if not all(k in p for k in [*targets, *carts]):
        return
    stamp = msg.header.stamp.sec
    for k in carts:
        if dist(first.setdefault(k, p[k]), p[k]) > .5:
            moved.add(k)
    peer_gap = min(peer_gap, *(dist(p[a], p[b]) for a, b in combinations(robots, 2)))
    cart_gap = min(cart_gap, *(dist(p[a], p[b]) for a, b in product(robots, carts)))
    if any(abs(q.position.z-DECK) > .01 for q in msg.pose if q.name in slots):
        print('Carton left deck height')
        finished.set()
        return
    placed = sum(dist(p[k], target) < .02 for k, target in slots.items())
    home = max(dist(p[k], targets[k]) for k in robots)
    complete = placed == JOBS and home < .08
    if complete or stamp >= 240:
        # Conservative bounding circles around the AMR and square cart footprints.
        ok = complete and peer_gap > 1.10 and cart_gap > 1.13 and len(moved) == len(carts)
        print(f'{"PASS" if ok else "CHECK"} at {stamp}s, {placed}/{JOBS} in slots, '
              f'max home error {home:.3f} m, {len(moved)} moving carts, '
              f'min centers AMR–AMR {peer_gap:.3f} m, AMR–cart {cart_gap:.3f} m')
        finished.set()


if __name__ == '__main__':
    node = Node()
    node.subscribe(Pose_V, '/world/depot/dynamic_pose/info', sample)
    print('Watching Gazebo poses for up to 240 simulated seconds', flush=True)
    if not finished.wait(timeout=900):
        print('Timed out. Check GZ_PARTITION and the simulation clock.')
    raise SystemExit(0 if ok else 1)
