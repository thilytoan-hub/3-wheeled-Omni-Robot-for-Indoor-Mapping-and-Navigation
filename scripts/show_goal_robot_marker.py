#!/usr/bin/env python3
import rospy
import math
import tf
from move_base_msgs.msg import MoveBaseActionGoal
from geometry_msgs.msg import PolygonStamped
from visualization_msgs.msg import Marker

class ErrorMarker:
    def __init__(self):
        rospy.init_node("error_marker_simple")

        self.pub = rospy.Publisher("/error_marker", Marker, queue_size=10)

        # Goal từ move_base
        rospy.Subscriber("/move_base/goal", MoveBaseActionGoal, self.goal_callback)

        # Robot pose từ footprint
        rospy.Subscriber("/move_base/global_costmap/footprint", PolygonStamped, self.footprint_callback)

        # TF listener để lấy hướng robot
        self.tf_listener = tf.TransformListener()

        self.goal_pose = None
        self.robot_x = None
        self.robot_y = None

        self.rate = rospy.Rate(10)
        self.run()

    def goal_callback(self, msg):
        self.goal_pose = msg.goal.target_pose.pose

    def footprint_callback(self, msg):
        pts = msg.polygon.points
        if len(pts) == 0:
            return

        # Tính tâm polygon (centroid)
        self.robot_x = sum(p.x for p in pts) / len(pts)
        self.robot_y = sum(p.y for p in pts) / len(pts)

    def quaternion_to_yaw(self, q):
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y*q.y + q.z*q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def get_robot_yaw(self):
        try:
            (_, rot) = self.tf_listener.lookupTransform("/map", "/base_link", rospy.Time(0))
            q = type("Quat", (object,), {"x":rot[0], "y":rot[1], "z":rot[2], "w":rot[3]})
            return self.quaternion_to_yaw(q)
        except:
            return None

    def normalize_angle(self, a):
        return math.atan2(math.sin(a), math.cos(a))

    def compute_error(self):
        if self.goal_pose is None or self.robot_x is None:
            return None, None

        # Sai số khoảng cách
        dx = self.goal_pose.position.x - self.robot_x
        dy = self.goal_pose.position.y - self.robot_y
        dist_err = math.sqrt(dx*dx + dy*dy)

        # Sai số góc
        yaw_goal = self.quaternion_to_yaw(self.goal_pose.orientation)
        yaw_robot = self.get_robot_yaw()

        if yaw_robot is None:
            return dist_err, None

        angle_err = self.normalize_angle(yaw_goal - yaw_robot)
        return dist_err, angle_err

    def make_marker(self, dist, angle):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD

        # Vị trí text ngay trên robot
        marker.pose.position.x = self.robot_x
        marker.pose.position.y = self.robot_y + 0.5
        marker.pose.position.z = 1.0

        marker.scale.z = 0.38

        marker.color.r = 0.0
        marker.color.g = 0.0
        marker.color.b = 1.0
        marker.color.a = 1.0

        marker.id = 1

        if angle is None:
            marker.text = f"Error: {dist:.3f} m, --- deg"
        else:
            marker.text = f"Error: {dist:.3f} m, {math.degrees(angle):.1f} deg"

        return marker

    def run(self):
        while not rospy.is_shutdown():
            dist, angle = self.compute_error()
            if dist is not None:
                self.pub.publish(self.make_marker(dist, angle))
            self.rate.sleep()


if __name__ == "__main__":
    ErrorMarker()