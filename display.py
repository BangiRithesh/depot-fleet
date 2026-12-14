"""ROS visualization topics. No commands or simulation ground truth."""
from math import cos, dist, sin

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray

from fleet import BAYS, HOMES, PICK

COLORS = ((.03, .78, 1.), (1., .52, .08), (.18, .88, .48))


class Display:
    def __init__(self, node):
        self.node = node
        prefix = '/'+node.get_name()
        self.plan = node.create_publisher(Path, prefix+'/plan', 2)
        self.trail = node.create_publisher(Path, prefix+'/trail', 2)
        self.markers = node.create_publisher(MarkerArray, '/fleet/markers', 10)
        self.history = []
        self.next = 0.

    def draw(self, position, goal, velocity):
        node = self.node
        if node.now() < self.next:
            return
        self.next = node.now()+.2
        stamp = node.get_clock().now().to_msg()

        def path(points):
            result = Path()
            result.header.frame_id, result.header.stamp = 'depot', stamp
            for x, y in points:
                pose = PoseStamped(header=result.header)
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = float(x), float(y), .08
                result.poses.append(pose)
            return result

        route = [position]
        if velocity != (0., 0.):
            route.append(tuple(x+2.8*v for x, v in zip(position, velocity)))
        if position != goal:
            route.append(goal)
        if not self.history or dist(position, self.history[-1]) > .15:
            self.history.append(position)
        self.plan.publish(path(route))
        self.trail.publish(path(self.history[-90:]))
        markers = MarkerArray()

        def mark(point, kind, size, color, label=''):
            msg = Marker(ns=node.get_name(), id=len(markers.markers), type=kind, text=label)
            msg.header.frame_id, msg.header.stamp = 'depot', stamp
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = *point, .2
            msg.scale.x, msg.scale.y, msg.scale.z = size
            msg.color.r, msg.color.g, msg.color.b, msg.color.a = *color, 1.
            markers.markers.append(msg)
            return msg

        color = COLORS[node.i]
        robot = mark(position, Marker.ARROW, (.95, .49, .46), color)
        robot.pose.orientation.w = cos(node.tracker.angle/2)
        robot.pose.orientation.z = sin(node.tracker.angle/2)
        label = f'{node.i+1}  {node.mode.upper()}'
        if node.job >= 0:
            label += f'  #{node.job+1}'
        mark((position[0], position[1]+.68), Marker.TEXT_VIEW_FACING, (.1, .1, .48), color, label)
        if node.i == 0:
            for k, point in enumerate((PICK, *BAYS, *HOMES)):
                text = ['BELT', 'RACK A', 'RACK B', 'RACK C', 'H1', 'H2', 'H3'][k]
                mark(point, Marker.CYLINDER, (.32, .32, .04), (.36, .4, .51))
                mark((point[0], point[1]-.56), Marker.TEXT_VIEW_FACING, (.1, .1, .43),
                     (.95, .96, .98), text)
        self.markers.publish(markers)
