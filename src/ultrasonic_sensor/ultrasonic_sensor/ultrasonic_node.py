#!/usr/bin/env python3

import time
import statistics

import RPi.GPIO as GPIO

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32

TRIG = 23
ECHO = 24


class UltrasonicNode(Node):

    def __init__(self):
        super().__init__("ultrasonic_node")

        self.publisher_ = self.create_publisher(
            Int32,
            "/ultrasonic_distance",
            10
        )

        GPIO.setwarnings(False)
        GPIO.setmode(GPIO.BCM)

        GPIO.setup(TRIG, GPIO.OUT)
        GPIO.setup(ECHO, GPIO.IN)

        GPIO.output(TRIG, False)
        time.sleep(2)

        self.timer = self.create_timer(
            0.2,
            self.publish_distance
        )

        self.get_logger().info("Ultrasonic node started")

    def single_read(self):

        # Ensure trigger is LOW
        GPIO.output(TRIG, False)
        time.sleep(0.000005)

        # Send 10 us pulse
        GPIO.output(TRIG, True)
        time.sleep(0.00001)
        GPIO.output(TRIG, False)

        timeout = time.time() + 0.04

        # Wait for echo to go HIGH
        while GPIO.input(ECHO) == 0:
            if time.time() > timeout:
                return -1

        pulse_start = time.time()

        # Wait for echo to go LOW
        while GPIO.input(ECHO) == 1:
            if time.time() > timeout:
                return -1

        pulse_end = time.time()

        # Calculate distance
        distance = (pulse_end - pulse_start) * 17150
        distance = int(round(distance))

        # Invalid measurements
        if distance < 2 or distance > 400:
            return -1

        return distance

    def measure_distance(self):

        readings = []

        for _ in range(7):

            d = self.single_read()

            # Only keep valid readings
            if d != -1:
                readings.append(d)

            time.sleep(0.02)

        # If at least 3 valid readings, use median
        if len(readings) >= 3:
            return int(statistics.median(readings))

        # Otherwise return 0 instead of -1
        return 0

    def publish_distance(self):

        distance = self.measure_distance()

        # Safety check: never publish -1
        if distance == -1:
            distance = 0

        msg = Int32()
        msg.data = distance

        self.publisher_.publish(msg)

        self.get_logger().info(f"Distance: {distance} cm")

    def destroy_node(self):

        GPIO.cleanup()
        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = UltrasonicNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()

    rclpy.shutdown()


if __name__ == "__main__":
    main()