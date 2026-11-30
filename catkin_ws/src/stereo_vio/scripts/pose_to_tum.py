#!/usr/bin/env python
"""Write a pose topic to a TUM file (timestamp tx ty tz qx qy qz qw, one line per message, the message's header stamp),
for evo. Takes nav_msgs/Odometry, geometry_msgs/PoseStamped or PoseWithCovarianceStamped (the type is looked up when
the topic appears). Private params: ~topic, ~output. Flushes every line; overwrites ~output at start."""
from __future__ import print_function

import rospy
import rostopic


def main():
    rospy.init_node("pose_to_tum")
    topic = rospy.get_param("~topic")
    output = rospy.get_param("~output")
    f = open(output, "w")
    count = [0]

    def write(stamp, p):
        f.write("%.9f %.6f %.6f %.6f %.9f %.9f %.9f %.9f\n" % (stamp.to_sec(), p.position.x, p.position.y,
                                                             p.position.z, p.orientation.x, p.orientation.y,
                                                             p.orientation.z, p.orientation.w))
        f.flush()
        count[0] += 1

    def callback(msg):
        pose = msg.pose.pose if hasattr(msg.pose, "pose") else msg.pose  # Odometry/PoseWithCovarianceStamped or PoseStamped
        write(msg.header.stamp, pose)

    rospy.loginfo("pose_to_tum: waiting for %s", topic)
    cls = None
    while cls is None and not rospy.is_shutdown():
        cls, _, _ = rostopic.get_topic_class(topic)
        if cls is None:
            rospy.sleep(0.5)
    if cls is None:
        return
    if cls._type not in ("nav_msgs/Odometry", "geometry_msgs/PoseStamped", "geometry_msgs/PoseWithCovarianceStamped"):
        rospy.logfatal("pose_to_tum: %s is %s, not a pose type", topic, cls._type)
        return
    rospy.Subscriber(topic, cls, callback, queue_size=1000)
    rospy.loginfo("pose_to_tum: %s (%s) -> %s", topic, cls._type, output)
    rospy.spin()
    f.close()
    print("pose_to_tum: %d poses of %s in %s" % (count[0], topic, output))


if __name__ == "__main__":
    main()
