#!/usr/bin/env python
"""Write a sensor_msgs/NavSatFix topic to a text file, one fix per line (the message's header stamp), for eval_runs.py,
which converts it to local ENU and filters it by status and covariance:
  stamp latitude longitude altitude status std_east std_north std_up
status: NavSatStatus (-1 no fix, 0 fix, 1 SBAS, 2 GBAS; RTK receivers usually report RTK fixed as 2). The std columns
are the square roots of position_covariance's diagonal (ENU), nan when the covariance type is unknown (0).
Private params: ~topic, ~output. Flushes every line; overwrites ~output at start."""
from __future__ import print_function

import math

import rospy
from sensor_msgs.msg import NavSatFix


def main():
    rospy.init_node("navsat_to_txt")
    topic = rospy.get_param("~topic")
    output = rospy.get_param("~output")
    f = open(output, "w")
    f.write("# stamp latitude longitude altitude status std_east std_north std_up  (%s)\n" % topic)
    count = [0]

    def callback(msg):
        if msg.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN:
            std = [float("nan")] * 3
        else:
            std = [math.sqrt(max(msg.position_covariance[i], 0.0)) for i in (0, 4, 8)]
        f.write("%.9f %.10f %.10f %.4f %d %.4f %.4f %.4f\n" % (msg.header.stamp.to_sec(), msg.latitude, msg.longitude,
                                                             msg.altitude, msg.status.status, std[0], std[1], std[2]))
        f.flush()
        count[0] += 1

    rospy.Subscriber(topic, NavSatFix, callback, queue_size=100)
    rospy.loginfo("navsat_to_txt: %s -> %s", topic, output)
    rospy.spin()
    f.close()
    print("navsat_to_txt: %d fixes of %s in %s" % (count[0], topic, output))


if __name__ == "__main__":
    main()
