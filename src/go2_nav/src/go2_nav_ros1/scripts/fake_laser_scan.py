#!/usr/bin/env python3
import math
import rospy
import tf2_ros
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid


def raycast(grid, width, height, resolution, origin_x, origin_y,
            x0, y0, angle, range_min, range_max):
    cos_a = math.cos(angle)
    sin_a = math.sin(angle)

    t = range_min
    while t <= range_max:
        px = x0 + cos_a * t
        py = y0 + sin_a * t
        col = int((px - origin_x) / resolution)
        row = int((py - origin_y) / resolution)
        if col < 0 or col >= width or row < 0 or row >= height:
            return range_max
        idx = row * width + col
        val = grid[idx]
        if val < 0:
            t += resolution * 0.5
            continue
        if val > 65:
            return t
        t += resolution * 0.5
    return range_max


class FakeLaserScan:
    def __init__(self):
        self.frame_id = rospy.get_param("~frame_id", "lidar_link")
        self.map_frame = rospy.get_param("~map_frame", "map")
        self.rate = rospy.get_param("~rate", 10.0)
        self.angle_min = rospy.get_param("~angle_min", -math.pi)
        self.angle_max = rospy.get_param("~angle_max", math.pi)
        self.angle_increment = rospy.get_param("~angle_increment", math.pi / 180.0)
        self.range_min = rospy.get_param("~range_min", 0.1)
        self.range_max = rospy.get_param("~range_max", 30.0)

        self.num_beams = int((self.angle_max - self.angle_min) / self.angle_increment) + 1

        self.grid = None
        self.width = 0
        self.height = 0
        self.resolution = 0.05
        self.origin_x = 0.0
        self.origin_y = 0.0

        self.pub = rospy.Publisher("/scan", LaserScan, queue_size=10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.map_sub = rospy.Subscriber("/map", OccupancyGrid, self.map_cb, queue_size=1)

        self.msg = LaserScan()
        self.msg.header.frame_id = self.frame_id
        self.msg.angle_min = self.angle_min
        self.msg.angle_max = self.angle_max
        self.msg.angle_increment = self.angle_increment
        self.msg.time_increment = 0.0
        self.msg.scan_time = 1.0 / self.rate
        self.msg.range_min = self.range_min
        self.msg.range_max = self.range_max
        self.msg.intensities = [0.0] * self.num_beams

        self.timer = rospy.Rate(self.rate)
        rospy.loginfo("fake_laser_scan raycasting against /map on /scan")

    def map_cb(self, msg):
        self.grid = list(msg.data)
        self.width = msg.info.width
        self.height = msg.info.height
        self.resolution = msg.info.resolution
        self.origin_x = msg.info.origin.position.x
        self.origin_y = msg.info.origin.position.y
        rospy.loginfo("fake_laser_scan: received map %dx%d @ %.3f m/pix",
                      self.width, self.height, self.resolution)

    def run(self):
        while not rospy.is_shutdown():
            now = rospy.Time.now()
            self.msg.header.stamp = now

            if self.grid is None:
                self.msg.ranges = [float("inf")] * self.num_beams
                self.pub.publish(self.msg)
                self.timer.sleep()
                continue

            try:
                tf = self.tf_buffer.lookup_transform(
                    self.map_frame, self.frame_id, rospy.Time(0),
                    rospy.Duration(0.3))
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException):
                self.msg.ranges = [float("inf")] * self.num_beams
                self.pub.publish(self.msg)
                self.timer.sleep()
                continue

            x0 = tf.transform.translation.x
            y0 = tf.transform.translation.y
            q = tf.transform.rotation
            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(siny, cosy)

            ranges = [float("inf")] * self.num_beams
            for i in range(self.num_beams):
                beam_angle = yaw + self.angle_min + i * self.angle_increment
                ranges[i] = raycast(
                    self.grid, self.width, self.height, self.resolution,
                    self.origin_x, self.origin_y,
                    x0, y0, beam_angle, self.range_min, self.range_max)

            self.msg.ranges = ranges
            self.pub.publish(self.msg)
            self.timer.sleep()


def main():
    rospy.init_node("fake_laser_scan")
    node = FakeLaserScan()
    node.run()


if __name__ == "__main__":
    main()
