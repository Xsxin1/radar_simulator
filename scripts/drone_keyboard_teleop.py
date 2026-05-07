#!/usr/bin/env python3

import tkinter as tk

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class DroneKeyboardTeleop(Node):
    def __init__(self):
        super().__init__('drone_keyboard_teleop')
        self.publisher = self.create_publisher(Twist, '/drone/cmd_vel', 10)
        self.horizontal_speed = 1.0
        self.vertical_speed = 0.7
        self.yaw_speed = 1.0
        self.roll_speed = 1.0
        self.pressed_keys = set()
        self.root = tk.Tk()
        self.root.title('Drone Keyboard Teleop')
        self.root.geometry('420x220')
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.root.bind('<KeyPress>', self.on_key_press)
        self.root.bind('<KeyRelease>', self.on_key_release)

        label = tk.Label(
            self.root,
            text=(
                'Focus this window to control the drone\n\n'
                'W/S: forward/back\n'
                'A/D: left/right\n'
                'Q/E: yaw left/right\n'
                'Z/C: roll left/right\n'
                'Space/Ctrl: up/down\n\n'
                'Release keys to stop'
            ),
            justify='left',
            padx=20,
            pady=20,
        )
        label.pack(fill='both', expand=True)
        self.root.focus_force()

        self.timer = self.create_timer(0.05, self.publish_command)
        self.closed = False
        self.get_logger().info('Focus the Drone Keyboard Teleop window to control the drone.')

    def on_key_press(self, event):
        self.pressed_keys.add(self.normalize_key(event.keysym))

    def on_key_release(self, event):
        self.pressed_keys.discard(self.normalize_key(event.keysym))

    @staticmethod
    def normalize_key(keysym):
        if len(keysym) == 1:
            return keysym.lower()
        return keysym

    def publish_command(self):
        msg = Twist()

        if 'w' in self.pressed_keys:
            msg.linear.x += self.horizontal_speed
        if 's' in self.pressed_keys:
            msg.linear.x -= self.horizontal_speed
        if 'a' in self.pressed_keys:
            msg.linear.y += self.horizontal_speed
        if 'd' in self.pressed_keys:
            msg.linear.y -= self.horizontal_speed
        if 'space' in self.pressed_keys:
            msg.linear.z += self.vertical_speed
        if 'Control_L' in self.pressed_keys or 'Control_R' in self.pressed_keys:
            msg.linear.z -= self.vertical_speed
        if 'q' in self.pressed_keys:
            msg.angular.z += self.yaw_speed
        if 'e' in self.pressed_keys:
            msg.angular.z -= self.yaw_speed
        if 'z' in self.pressed_keys:
            msg.angular.x += self.roll_speed
        if 'c' in self.pressed_keys:
            msg.angular.x -= self.roll_speed

        self.publisher.publish(msg)

    def spin_tk(self):
        if self.closed:
            return
        self.root.update_idletasks()
        self.root.update()

    def close(self):
        self.closed = True
        self.pressed_keys.clear()
        self.publisher.publish(Twist())
        self.root.destroy()


def main():
    rclpy.init()
    node = DroneKeyboardTeleop()
    try:
        while rclpy.ok() and not node.closed:
            rclpy.spin_once(node, timeout_sec=0.01)
            node.spin_tk()
    except KeyboardInterrupt:
        pass
    finally:
        node.publisher.publish(Twist())
        if not node.closed:
            node.root.destroy()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
