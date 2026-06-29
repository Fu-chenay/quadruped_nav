#!/usr/bin/env python3
import rospy
import tf
from nav_msgs.msg import Odometry
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SetModelState
import math

class OdomToGazebo:
    def __init__(self):
        self.model_name = rospy.get_param('~model_name', 'go2')
        self.z_offset = rospy.get_param('~z_offset', 0.2)
        self.odom = Odometry()
        self.has_odom = False
        rospy.Subscriber('/odom', Odometry, self.odom_callback)
        rospy.wait_for_service('/gazebo/set_model_state')
        self.set_state = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
        rospy.Timer(rospy.Duration(0.02), self.update)
        rospy.loginfo('odom_to_gazebo bridge started for model: %s', self.model_name)

    def odom_callback(self, msg):
        self.odom = msg
        self.has_odom = True

    def update(self, event):
        if not self.has_odom:
            return

        x = self.odom.pose.pose.position.x
        y = self.odom.pose.pose.position.y
        q = self.odom.pose.pose.orientation
        _, _, yaw = tf.transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])

        twist_linear = self.odom.twist.twist.linear
        twist_angular = self.odom.twist.twist.angular

        state = ModelState()
        state.model_name = self.model_name
        state.pose.position.x = x
        state.pose.position.y = y
        state.pose.position.z = self.z_offset
        state.pose.orientation.x = q.x
        state.pose.orientation.y = q.y
        state.pose.orientation.z = q.z
        state.pose.orientation.w = q.w
        state.reference_frame = 'world'
        state.twist.linear.x = twist_linear.x
        state.twist.linear.y = twist_linear.y
        state.twist.linear.z = 0.0
        state.twist.angular.x = 0.0
        state.twist.angular.y = 0.0
        state.twist.angular.z = twist_angular.z

        try:
            self.set_state(state)
        except Exception as e:
            rospy.logwarn_throttle(5, 'set_model_state failed: %s', e)

if __name__ == '__main__':
    rospy.init_node('odom_to_gazebo')
    OdomToGazebo()
    rospy.spin()
