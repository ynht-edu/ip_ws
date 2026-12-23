#!/usr/bin/env python3
"""Run timed commands and save a CSV with the same columns as log_serial.py.

ros2 run ip_bringup record_run.py FILE.csv DURATION ["time:command" ...]

commands: swing_up, balance, stop, zero
          r <meter>                   go to a setpoint and stay
          sine <meter> <period_s>     follow a sine
          square <meter> <period_s>   jump between + and - the amplitude
example:  ros2 run ip_bringup record_run.py data/run1.csv 45 "2:swing_up" "20:r 0.03" "32:r 0"
"""
import csv
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger

SERVICES = ('swing_up', 'balance', 'stop', 'zero')
MODE_NUMBERS = {'idle': 0, 'waiting': 3, 'balancing': 4, 'swing_up': 5}
COLUMNS = ['t_ms', 'x_m', 'th_rad', 'u_pwm', 'F_N', 'mode',
           'xd_hat', 'thd_hat', 'r_m', 'E', 'd_N', 'traj_m']
PATTERNS = {
    'sine': lambda phase: math.sin(2.0 * math.pi * phase),
    'square': lambda phase: 1.0 if phase % 1.0 < 0.5 else -1.0}
PATTERN_PERIOD = 0.02
STATE_TIMEOUT = 10.0


class Recorder(Node):

    def __init__(self, writer):
        super().__init__('ip_recorder')
        self.writer = writer
        self.start_stamp = None
        self.rows = 0
        self.duty = 0.0
        self.mode = 'idle'
        self.reference = 0.0
        self.energy = 0.0
        self.disturbance = 0.0
        self.trajectory = 0.0
        self.pattern = None
        self.pattern_start = 0.0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(JointState, '/ip/controller/joint_states', self.on_state, 50)
        self.create_subscription(Float64, '/ip/cmd', self.on_duty, 50)
        self.create_subscription(String, '/ip/controller/mode', self.on_mode, latched)
        self.create_subscription(Float64, '/ip/controller/energy', self.on_energy, 50)
        self.create_subscription(Float64, '/ip/controller/disturbance', self.on_disturbance, 50)
        self.create_subscription(Float64, '/ip/controller/trajectory', self.on_trajectory, 50)
        self.create_subscription(Float64, '/ip/controller/reference', self.on_reference, 50)
        self.create_timer(PATTERN_PERIOD, self.publish_pattern)
        self.reference_pub = self.create_publisher(Float64, '/ip/controller/reference', 1)
        self.service_clients = {
            name: self.create_client(Trigger, '/ip/controller/' + name) for name in SERVICES}

    def on_duty(self, msg):
        self.duty = msg.data

    def on_energy(self, msg):
        self.energy = msg.data

    def on_disturbance(self, msg):
        self.disturbance = msg.data

    def on_trajectory(self, msg):
        self.trajectory = msg.data

    def on_reference(self, msg):
        self.reference = msg.data

    def on_mode(self, msg):
        if msg.data != self.mode:
            print(f'mode: {msg.data}')
        self.mode = msg.data

    def on_state(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.start_stamp is None:
            self.start_stamp = stamp
        is_driven = self.mode in ('balancing', 'swing_up')
        self.writer.writerow([
            round((stamp - self.start_stamp) * 1000),
            f'{msg.position[0]:.5f}', f'{msg.position[1]:.5f}',
            round(self.duty * 255) if is_driven else 0,
            f'{msg.effort[0]:.3f}', MODE_NUMBERS.get(self.mode, 0),
            f'{msg.velocity[0]:.4f}', f'{msg.velocity[1]:.4f}',
            f'{self.reference:.3f}', f'{self.energy:.3f}', f'{self.disturbance:.3f}',
            f'{self.trajectory:.5f}'])
        self.rows += 1

    def send(self, command):
        if command in SERVICES:
            future = self.service_clients[command].call_async(Trigger.Request())
            future.add_done_callback(lambda done: self.report(command, done.result()))
            if command == 'swing_up':
                self.pattern = None
                self.reference = 0.0
            return

        name, *values = command.split()
        if name == 'r':
            self.pattern = None
            self.reference_pub.publish(Float64(data=float(values[0])))
        else:
            self.pattern = (PATTERNS[name], float(values[0]), float(values[1]))
            self.pattern_start = time.monotonic()

    def publish_pattern(self):
        if self.pattern is None:
            return
        shape, amplitude, period = self.pattern
        phase = (time.monotonic() - self.pattern_start) / period
        self.reference_pub.publish(Float64(data=amplitude * shape(phase)))

    def report(self, command, response):
        if not response.success:
            print(f'{command} refused: {response.message}')


def parse_command(text):
    when, command = text.split(':', 1)
    command = command.strip()
    if command in SERVICES:
        return float(when), command

    name, *values = command.split()
    numbers = [float(value) for value in values]
    is_setpoint = name == 'r' and len(numbers) == 1
    is_pattern = name in PATTERNS and len(numbers) == 2 and numbers[1] > 0.0
    if not (is_setpoint or is_pattern) or not all(math.isfinite(n) for n in numbers):
        raise ValueError(f'unknown command: {command}')
    return float(when), command


def wait_until_ready(node):
    deadline = time.monotonic() + STATE_TIMEOUT
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        services_ready = all(c.service_is_ready() for c in node.service_clients.values())
        if node.rows > 0 and services_ready:
            return True
    return False


def record(node, commands, duration):
    start = time.monotonic()
    while time.monotonic() - start < duration:
        elapsed = time.monotonic() - start
        while commands and commands[0][0] <= elapsed:
            command = commands.pop(0)[1]
            print(f'[{elapsed:6.2f} s] {command}')
            node.send(command)
        rclpy.spin_once(node, timeout_sec=0.01)


def stop_motor(node):
    node.send('stop')
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 1
    file_name = sys.argv[1]
    duration = float(sys.argv[2])
    commands = sorted(parse_command(text) for text in sys.argv[3:])

    if os.path.exists(file_name):
        print(f'{file_name} already exists, choose another name')
        return 1
    os.makedirs(os.path.dirname(file_name) or '.', exist_ok=True)

    # Ctrl+C has to reach this script first so it can still send the stop.
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    with open(file_name, 'w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(COLUMNS)
        node = Recorder(writer)
        try:
            if not wait_until_ready(node):
                print('no data from ip_controller, is the launch running?')
                return 1
            record(node, commands, duration)
        except KeyboardInterrupt:
            print('interrupted')
        finally:
            stop_motor(node)
            print(f'{node.rows} rows saved to {file_name}')
            node.destroy_node()
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
