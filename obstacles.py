"""Local cost layer derived only from SLAM and the latest laser scan."""
import numpy as np


def observed(occupied, origin, angle, msg):
    """Clear old SLAM hits along unobstructed rays and insert current hits."""
    ranges = np.asarray(msg.ranges)
    theta = msg.angle_min + np.arange(len(ranges))*msg.angle_increment + angle
    valid = np.isfinite(ranges) & (ranges > msg.range_min) & (ranges < msg.range_max)
    hits = ranges[valid, None]*np.column_stack((np.cos(theta[valid]), np.sin(theta[valid])))
    delta = occupied-origin
    polar = np.arctan2(delta[:, 1], delta[:, 0])-angle-msg.angle_min
    index = np.rint((polar % (2*np.pi))/msg.angle_increment).astype(int) % len(ranges)
    clear = np.hypot(*delta.T)+.12 < ranges[index]
    return hits, np.vstack((occupied[~clear], hits+origin))


def blocked(points, start, end):
    """Reject swept paths inside the buffer, allowing escape if it closes in."""
    v = np.subtract(end, start)
    delta = points-start
    along = delta @ v
    delta = delta[along > 0.]
    t = np.minimum(1., along[along > 0.] / (v @ v + 1e-10))
    gaps = delta-t[:, None]*v
    return np.any(np.einsum('ij,ij->i', gaps, gaps) < .93**2)
