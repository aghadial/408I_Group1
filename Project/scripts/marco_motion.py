#!/usr/bin/env python3

import rospy, math, threading
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, String, Empty
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion

STOPPED, MOVING, TURNING = 'stopped', 'moving', 'turning'


def wrap(angle):
    """Wrap an angle in radians to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class MarcoMotion:
    def __init__(self):
        rospy.init_node('marco_motion_node')

        # Parameters
        self.drive_speed = rospy.get_param('~drive_speed', 0.2)        # m/s after "Start"
        self.polo_speed = rospy.get_param('~polo_speed', 0.15)         # m/s after aiming at the best heading
        self.search_step = math.radians(rospy.get_param('~search_step_deg', -90.0))  # first turn of a pair
        self.drive_between = rospy.get_param('~drive_between_samples', False)        # drive while waiting for 2nd Polo?
        self.max_turn_speed = rospy.get_param('~max_turn_speed', 0.8)  # rad/s
        self.min_turn_speed = rospy.get_param('~min_turn_speed', 0.15) # rad/s, to overcome friction
        self.turn_gain = rospy.get_param('~turn_gain', 1.0)
        self.turn_tolerance = math.radians(rospy.get_param('~turn_tolerance_deg', 3.0))
        self.turn_timeout = rospy.get_param('~turn_timeout', 8.0)      # s
        self.pause_duration = rospy.get_param('~pause_duration', 2.0)

        # State (all touched under self.lock, since ROS callbacks run in threads)
        self.lock = threading.Lock()
        self.yaw = None            # latest odometry yaw, radians
        self.mode = STOPPED
        self.active = False        # True between "Start" and "Stop"
        self.prev_command = None
        self.samples = []          # [(yaw, level), ...] for the current comparison
        self.target_yaw = None
        self.turn_started = 0.0
        self.after_turn_speed = 0.0
        self.linear = 0.0
        self.angular = 0.0

        self.pause_until = 0.0

        self.move_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        rospy.Subscriber('/odom', Odometry, self.odom_callback)
        rospy.Subscriber('/audio/command', String, self.command_callback, queue_size=10)
        rospy.Subscriber('/audio/level', Float32, self.level_callback, queue_size=10)
        rospy.Subscriber('/marco/played', Empty, self.played_callback)

    # ---------- callbacks ----------

    def odom_callback(self, msg):
        q = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.yaw = yaw  # radians

    def command_callback(self, msg):
        """Start / Stop only. The recognizer republishes its last command
        continuously, so act only when the command changes."""
        cmd = msg.data
        with self.lock:
            if cmd == self.prev_command:
                return
            self.prev_command = cmd

            if cmd == 'Stop':
                rospy.logwarn("STOP received")
                self.active = False
                self.mode = STOPPED
                self.samples = []
                self.target_yaw = None
                self.linear = 0.0
                self.angular = 0.0
                self.move_pub.publish(Twist())  # brake right now, don't wait for the loop
            elif cmd in ('Start', 'Begin'):
                rospy.loginfo("START received")
                self.active = True
                self.samples = []
                self.mode = MOVING
                self.linear = self.drive_speed
                self.angular = 0.0

    def played_callback(self, msg):
        with self.lock:
            if self.active:
                self.pause_until = rospy.Time.now().to_sec() + self.pause_duration

    def level_callback(self, msg):
        """One message = one heard 'Polo' (the recognizer publishes level only
        for Polo). Latch the heading at this moment together with the level."""
        with self.lock:
            if not self.active or self.mode == TURNING or self.yaw is None:
                return

            self.samples.append((self.yaw, msg.data))
            rospy.loginfo(f"Polo level {msg.data:.1f} at yaw {math.degrees(self.yaw):.1f} deg "
                          f"({len(self.samples)}/2)")

            if len(self.samples) == 1:
                # First reading: turn a fixed step and listen again
                target = wrap(self.yaw + self.search_step)
                self.after_turn_speed = self.polo_speed if self.drive_between else 0.0
            else:
                # Second reading: aim at the louder heading and go
                best_yaw, best_level = max(self.samples, key=lambda s: s[1])
                rospy.loginfo(f"Louder at {math.degrees(best_yaw):.1f} deg, turning there")
                target = best_yaw
                self.after_turn_speed = self.polo_speed
                self.samples = []

            self.begin_turn(target)

    # ---------- motion ----------

    def begin_turn(self, target_yaw):
        self.target_yaw = target_yaw
        self.turn_started = rospy.Time.now().to_sec()
        self.mode = TURNING
        self.linear = 0.0

    def update_turn(self):
        err = wrap(self.target_yaw - self.yaw)
        timed_out = rospy.Time.now().to_sec() - self.turn_started > self.turn_timeout

        if abs(err) < self.turn_tolerance or timed_out:
            if timed_out:
                rospy.logwarn("Turn timed out")
            self.mode = MOVING
            self.linear = self.after_turn_speed
            self.angular = 0.0
            return

        w = max(-self.max_turn_speed, min(self.max_turn_speed, self.turn_gain * err))
        if abs(w) < self.min_turn_speed:
            w = math.copysign(self.min_turn_speed, err)
        self.linear = 0.0
        self.angular = w

    def run(self):
        rate = rospy.Rate(10)
        rospy.sleep(0.5)
        while not rospy.is_shutdown():
            with self.lock:
                paused = rospy.Time.now().to_sec() < self.pause_until
                if paused:
                    if self.mode == TURNING:
                        self.turn_started += 0.1   # don't let the pause eat the turn timeout
                    cmd = Twist()                  # all zeros: hold still
                else:
                    if self.mode == TURNING and self.yaw is not None:
                        self.update_turn()
                    cmd = Twist()
                    cmd.linear.x = self.linear
                    cmd.angular.z = self.angular
            self.move_pub.publish(cmd)
            rate.sleep()


if __name__ == '__main__':
    try:
        MarcoMotion().run()
    except rospy.ROSInterruptException:
        pass