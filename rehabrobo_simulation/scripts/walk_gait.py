#!/usr/bin/env python3
"""
walk_gait.py

Simple gait generator for a 2-leg robot:
Publishes position (Float64) commands to per-joint JointPositionControllers.

Usage:
  python3 walk_gait.py

Tweak parameters below (frequency, amplitudes, duty cycle) to change gait.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
import math
import time

class WalkGait(Node):
    def __init__(self):
        super().__init__('walk_gait')

        # Publishers for JointPositionController command topics
        # (Matches the controllers you defined in ros2_controllers.yaml)
        self.pub = {
            'right_hip': self.create_publisher(Float64, '/right_hip_position_controller/command', 10),
            'right_knee': self.create_publisher(Float64, '/right_knee_position_controller/command', 10),
            'right_ankle': self.create_publisher(Float64, '/right_ankle_position_controller/command', 10),
            'left_hip': self.create_publisher(Float64, '/left_hip_position_controller/command', 10),
            'left_knee': self.create_publisher(Float64, '/left_knee_position_controller/command', 10),
            'left_ankle': self.create_publisher(Float64, '/left_ankle_position_controller/command', 10),
        }

        # ---- GAIT PARAMETERS (tweak these) ----
        self.rate_hz = 50.0           # publish rate (Hz) - keep >= controller update rate
        self.step_freq = 0.4          # gait cycle frequency (Hz) -> 0.4 Hz = 2.5 s per cycle
        self.hip_amp = 0.35           # hip swing amplitude (rad)
        self.knee_swing_amp = 0.9     # knee flex amplitude during swing (rad)
        self.ankle_amp = 0.25         # ankle compensation amplitude (rad)
        self.phase_offset = math.pi   # left vs right phase (pi = alternate legs)
        self.swing_duty = 0.4         # fraction of cycle in swing phase (0..1) - e.g. 0.4 => 40% swing, 60% stance
        self.knee_stance_offset = 0.05 # small knee bend during stance for compliance
        self.max_joint = 2.5
        self.min_joint = -2.5
        # ---------------------------------------

        self.timer = self.create_timer(1.0 / self.rate_hz, self.on_timer)
        self.t0 = time.time()
        self.get_logger().info(f'walk_gait started: step_freq={self.step_freq} Hz, rate={self.rate_hz} Hz')

    def on_timer(self):
        t = time.time() - self.t0
        phase = (t * self.step_freq) % 1.0  # 0..1 per gait cycle

        # hips: sinusoidal forward/back swing
        hip_r = self.hip_amp * math.sin(2.0 * math.pi * self.step_freq * t)
        hip_l = self.hip_amp * math.sin(2.0 * math.pi * self.step_freq * t + self.phase_offset)

        # knees: pulse during swing to lift the foot
        knee_r = self.knee_wave(phase, side='right')
        knee_l = self.knee_wave((phase + 0.5) % 1.0, side='left')  # left is opposite phase

        # ankles: small sinusoidal compensation, phase-matched to hip
        ankle_r = self.ankle_amp * math.sin(2.0 * math.pi * self.step_freq * t + math.pi/6)
        ankle_l = self.ankle_amp * math.sin(2.0 * math.pi * self.step_freq * t + math.pi/6 + self.phase_offset)

        # Publish clamped values
        self.publish('right_hip', hip_r)
        self.publish('left_hip', hip_l)
        self.publish('right_knee', knee_r)
        self.publish('left_knee', knee_l)
        self.publish('right_ankle', ankle_r)
        self.publish('left_ankle', ankle_l)

    def knee_wave(self, phase, side=''):
        """
        Generate knee joint angle:
        - If in swing (phase < swing_duty): knee follows a half-sine from 0 -> max -> 0
        - Else (stance): small offset to keep slight bend
        """
        if phase < self.swing_duty:
            s = phase / max(1e-6, self.swing_duty)  # 0..1 through swing
            # half-sine for smooth flex+extend
            knee = self.knee_swing_amp * math.sin(math.pi * s)
        else:
            # stance: small oscillation or keep small bend
            knee = self.knee_stance_offset
        return self.clamp(knee)

    def publish(self, name, v):
        v = float(v)
        v = max(self.min_joint, min(self.max_joint, v))
        m = Float64()
        m.data = v
        self.pub[name].publish(m)

    def clamp(self, v):
        return max(self.min_joint, min(self.max_joint, v))

def main(args=None):
    rclpy.init(args=args)
    node = WalkGait()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
