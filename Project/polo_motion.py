#!/usr/bin/env python3
"""
Motion node for the Polo robot.

Voice control (same /audio/command topic Marco uses):
  "Start" / "Begin" -> Polo starts moving
  "Stop"            -> Polo brakes immediately and stays still

Behavior while active:
  WANDER  - drive forward with a random gentle curve, held for a few seconds
  AVOID   - other robot visible: stop and turn away from it
  CLEAR   - other robot just left view: keep turning the same way briefly so
            the robot doesn't immediately drive back toward it

Velocity commands are rate-limited (ramped) so the robot moves smoothly.
Stop bypasses the ramp so the robot halts right away.
"""

import random
import threading
import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32, String

WANDER, AVOID, CLEAR = 'WANDER', 'AVOID', 'CLEAR'


class PoloMotion:
    def __init__(self):
        rospy.init_node('polo_motion_node', anonymous=True)

        # Tunables
        self.rate_hz = 20.0
        self.wander_lin = (0.10, 0.15)       # m/s
        self.wander_ang = (-0.5, 0.5)        # rad/s
        self.wander_hold = (2.0, 4.0)        # seconds each random command is held
        self.avoid_gain = 1.5                # rad/s per unit of error
        self.avoid_min_turn = 1.0            # rad/s, minimum turn rate when avoiding
        self.avoid_max_turn = 2.0            # rad/s
        self.avoid_lin = 0.0                 # m/s while avoiding (0 = turn in place)
        self.clear_time = 1.0                # seconds to keep turning after losing it
        self.stale_timeout = 1.0             # seconds without a detection msg -> ignore
        self.max_lin_accel = 0.2             # m/s^2
        self.max_ang_accel = 2.0             # rad/s^2

        # Voice control
        command_topic = rospy.get_param('~command_topic', '/audio/command')
        self.start_words = ('start', 'begin')
        self.stop_words = ('stop',)

        # State shared between callbacks and the main loop
        self.lock = threading.Lock()
        self.active = rospy.get_param('~start_active', False)  # wait for "Start" by default
        self.prev_command = None

        # Inputs
        self.marco_detected = False
        self.marco_error = 0.0
        self.last_msg_time = rospy.get_time()

        # Internal state
        self.state = WANDER
        self.turn_dir = 1.0                  # +1 = left, -1 = right
        self.clear_until = 0.0
        self.wander_until = 0.0
        self.target_lin = 0.0
        self.target_ang = 0.0
        self.cur_lin = 0.0
        self.cur_ang = 0.0

        self.rate = rospy.Rate(self.rate_hz)
        self.move_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        rospy.Subscriber('/object_detected', Bool, self.detection_callback, queue_size=1)
        rospy.Subscriber('/object_error', Float32, self.error_callback, queue_size=1)
        rospy.Subscriber('/audio/command', String, self.command_callback, queue_size=10)

        rospy.on_shutdown(self.stop)

        if self.active:
            rospy.loginfo("Polo active at startup")
        else:
            rospy.loginfo("Polo waiting for 'Start' on %s", command_topic)

    # Callbacks
    def detection_callback(self, msg):
        self.marco_detected = msg.data
        self.last_msg_time = rospy.get_time()

    def error_callback(self, msg):
        self.marco_error = msg.data

    def command_callback(self, msg):
        """The recognizer republishes its last command continuously, so only
        act when the command actually changes."""
        cmd = msg.data.strip().lower()
        
        with self.lock:
            if cmd == self.prev_command:
                return
            self.prev_command = cmd
            rospy.loginfo(f"Command heard: {cmd}")

            if cmd in self.stop_words:
                rospy.logwarn("STOP received")
                self.active = False
                self.state = WANDER
                self.wander_until = 0.0
                self.target_lin = self.target_ang = 0.0
                self.cur_lin = self.cur_ang = 0.0     # no ramp-down: brake now
                self.move_pub.publish(Twist())        # don't wait for the loop
            elif cmd in self.start_words:
                rospy.loginfo("START received")
                self.active = True
                self.state = WANDER
                self.wander_until = 0.0               # fresh random pick
                self.cur_lin = self.cur_ang = 0.0     # ramp up from standstill

    # Helpers
    @staticmethod
    def ramp(current, target, max_step):
        if target > current:
            return min(current + max_step, target)
        return max(current - max_step, target)

    def stop(self):
        self.move_pub.publish(Twist())

    def pick_wander(self, now):
        self.target_lin = random.uniform(*self.wander_lin)
        self.target_ang = random.uniform(*self.wander_ang)
        self.wander_until = now + random.uniform(*self.wander_hold)

    # Main loop
    def move(self):
        rospy.sleep(0.5)
        dt = 1.0 / self.rate_hz

        while not rospy.is_shutdown():
            now = rospy.get_time()

            with self.lock:
                if not self.active:
                    # Stopped: keep publishing zeros as a heartbeat
                    self.cur_lin = self.cur_ang = 0.0
                    cmd = Twist()
                else:
                    self.update_active(now, dt)
                    cmd = Twist()
                    cmd.linear.x = self.cur_lin
                    cmd.angular.z = self.cur_ang

            self.move_pub.publish(cmd)
            self.rate.sleep()

    def update_active(self, now, dt):
        """Run one step of the wander/avoid/clear logic. Caller holds the lock."""
        # Treat the detector as "not seeing it" if it has gone silent
        seen = self.marco_detected and (now - self.last_msg_time) < self.stale_timeout

        # State transitions
        if seen:
            if self.state != AVOID:
                rospy.loginfo("Other robot detected: avoiding")
            self.state = AVOID
        elif self.state == AVOID:
            # Just lost it: keep turning the same way for a moment
            self.state = CLEAR
            self.clear_until = now + self.clear_time
        elif self.state == CLEAR and now >= self.clear_until:
            self.state = WANDER
            self.wander_until = 0.0  # force a fresh random pick

        # Choose target velocities for the current state
        if self.state == AVOID:
            # error > 0: target on the right -> turn left (positive z)
            # error < 0: target on the left  -> turn right (negative z)
            if abs(self.marco_error) > 0.05:
                self.turn_dir = 1.0 if self.marco_error > 0 else -1.0
            # If dead center, keep the previous direction
            turn = abs(self.avoid_gain * self.marco_error)
            turn = max(self.avoid_min_turn, min(self.avoid_max_turn, turn))
            self.target_lin = self.avoid_lin
            self.target_ang = self.turn_dir * turn

        elif self.state == CLEAR:
            self.target_lin = 0.0
            self.target_ang = self.turn_dir * self.avoid_min_turn

        else:  # WANDER
            if now >= self.wander_until:
                self.pick_wander(now)

        # Smooth the commands
        self.cur_lin = self.ramp(self.cur_lin, self.target_lin, self.max_lin_accel * dt)
        self.cur_ang = self.ramp(self.cur_ang, self.target_ang, self.max_ang_accel * dt)


if __name__ == '__main__':
    try:
        PoloMotion().move()
    except rospy.ROSInterruptException:
        pass
