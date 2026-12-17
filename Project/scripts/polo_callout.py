#!/usr/bin/env python3

import rospy
from pathlib import Path
from std_msgs.msg import String
from sound_play.libsoundplay import SoundClient

class PoloCallout():
    def __init__(self):
        rospy.init_node('polo_callout_node')

        self.polo = str(Path('/home/ubuntu/catkin_ws/src/polo.wav'))

        self.client = SoundClient()
        rospy.sleep(1.0)
        self.last_response = 0.0

        self.command_sub = rospy.Subscriber('/audio/command', String, self.marco_callback, queue_size=10)
    
    def marco_callback(self, msg):
        if msg.data == "Marco":
            current_time = rospy.get_time()

            if current_time - self.last_response >= 4.5:
                self.last_response = current_time

                rospy.loginfo("Heard Marco! Responding Polo.")
                self.client.playWave(str(self.polo), 1.0)

if __name__ == "__main__":
    try:
        callout = PoloCallout()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass