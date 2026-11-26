#!/usr/bin/env python
"""ROS 1 node: forward /scan to tools/speed_track.py over local UDP (see jetracer_llm/scanlink.py).

Start ONLY the LiDAR driver next to it, not slam.launch (slam.launch also starts gscam and the
base node, which would fight with jetcam / NvidiaRacecar):
    ls $(rospack find jetracer)/launch        # look for a lidar-only launch file
    roslaunch jetracer lidar.launch           # name to be checked on the car
    rosrun jetracer_llm scan_bridge_node.py
"""
from __future__ import division
import os
import socket
import sys
import rospy
from sensor_msgs.msg import LaserScan
try:
    from jetracer_llm import scanlink
except ImportError:
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
    from jetracer_llm import scanlink


class Bridge(object):
    def __init__(self):
        self.addr = ('127.0.0.1', int(rospy.get_param('~port', scanlink.PORT)))
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq = 0
        rospy.Subscriber('/scan', LaserScan, self.on_scan, queue_size=1)

    def on_scan(self, m):
        st = m.header.stamp.to_sec()
        age = rospy.Time.now().to_sec() - st if st > 0 else m.scan_time
        self.seq += 1
        self.sock.sendto(scanlink.pack(self.seq, age, m.angle_min, m.angle_increment,
                                       m.range_min, m.range_max, m.ranges), self.addr)
        if self.seq % 50 == 1:
            rospy.loginfo('scan %d: %d beams, age %.0f ms', self.seq, len(m.ranges), 1000 * age)


if __name__ == '__main__':
    rospy.init_node('scan_bridge')
    Bridge()
    rospy.spin()
