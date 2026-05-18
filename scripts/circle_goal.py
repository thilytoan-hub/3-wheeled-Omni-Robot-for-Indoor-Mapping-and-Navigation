#!/usr/bin/env python3
import rospy
import actionlib
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
import tf
import math

R = 0.5     # bán kính hình tròn
N = 40  # số lượng goal
FIXED_YAW = math.radians(90)   # Hướng cố định 30 độ (robot luôn giữ hướng này)

def create_circle_goals():
    goals = []
    for i in range(N):
        theta = 2 * math.pi * i / N   # chia đều góc

        x = R * math.cos(theta)
        y = R * math.sin(theta)

        yaw = FIXED_YAW               # không còn hướng tiếp tuyến, luôn cố định 30°

        goals.append([x, y, yaw])
    return goals


def create_goal(x, y, yaw):
    goal = MoveBaseGoal()
    goal.target_pose.header.frame_id = "map"
    goal.target_pose.header.stamp = rospy.Time.now()

    goal.target_pose.pose.position.x = x
    goal.target_pose.pose.position.y = y

    q = tf.transformations.quaternion_from_euler(0, 0, yaw)
    goal.target_pose.pose.orientation.x = q[0]
    goal.target_pose.pose.orientation.y = q[1]
    goal.target_pose.pose.orientation.z = q[2]
    goal.target_pose.pose.orientation.w = q[3]

    return goal


if __name__ == '__main__':
    rospy.init_node('multi_goal_nav')

    goals = create_circle_goals()

    client = actionlib.SimpleActionClient('/move_base', MoveBaseAction)
    rospy.loginfo("Waiting for move_base action server...")
    client.wait_for_server()
    rospy.loginfo("Connected to move_base!")

    for i, (x, y, yaw) in enumerate(goals):
        rospy.loginfo(f"Sending goal {i+1}: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}")
        goal = create_goal(x, y, yaw)
        client.send_goal(goal)
        client.wait_for_result()

        result = client.get_state()
        if result == 3:
            rospy.loginfo(f"Goal {i+1} reached!")
        else:
            rospy.logwarn(f"Goal {i+1} failed with state {result}")

    rospy.loginfo("All circle goals completed!")