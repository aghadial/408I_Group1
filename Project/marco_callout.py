#!/usr/bin/env python3

import rospy
from sound_play.libsoundplay import SoundClient
from pathlib import Path
from std_msgs.msg import String, Empty

class MarcoCallout:
    def __init__(self):
        rospy.init_node('marco_callout_node')

        self.start = False
        
        self.marco = str(Path("/home/ubuntu/catkin_ws/src/marco.wav"))
        
        self.client = SoundClient()
        self.played_pub = rospy.Publisher('/marco/played', Empty, queue_size=1)
        rospy.sleep(1)
        
        self.rate = rospy.Rate(0.2)  # Every 5 seconds

        self.command_sub = rospy.Subscriber('/audio/command', String, self.command_callback)

    def command_callback(self, msg):
        command = msg.data
        if command == "Stop":
            self.start = False
        elif command == "Begin":
            self.start = True

    def run(self):
        while not rospy.is_shutdown():
            if self.start:
                self.client.playWave(self.marco, 1.0)
                rospy.sleep(1)
                self.played_pub.publish(Empty())
                self.rate.sleep()
            else:
                rospy.sleep(0.05)

if __name__ == "__main__":
    try:
        callout = MarcoCallout()
        callout.run()
    except rospy.ROSInterruptException:
        pass