#!/usr/bin/env python3

import math
from collections import deque

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage

filename = "Scripts/Logs/logs.txt"
class Logger(Node):
    def __init__(self):
        super().__init__('logger')
        with open(filename, "w") as file:
            file.write("")
        self.curentValue = None
        self.create_subscription(Odometry, '/truth', self.cb, 10)
        self.timer = self.create_timer(0.2, self.log)
        self.start_time = self.get_clock().now()
    def log(self):
        time = self.get_clock().now() - self.start_time
        with open(filename, "a") as file:
            file.write(f"\n{time}: {self.curentValue}")
        
    def cb(self, m):
        self.curentValue = m


def main():
    rclpy.init()
    rclpy.spin(Logger())


if __name__ == '__main__':
    main()
