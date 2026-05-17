#!/usr/bin/env python3

import tkinter as tk

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class Rmua19KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('rmua19_keyboard_teleop')
        self.publisher = self.create_publisher(Twist, '/rmua19/cmd_vel', 10)
        self.linear_speed = 1.0
        self.yaw_speed = 12
        self.min_yaw_speed = 0.2
        self.max_yaw_speed = 30.0
        self.yaw_speed_step = 0.5
        self.spin_mode = False
        self.pressed_keys = set()
        self.closed = False

        self.root = tk.Tk()
        self.root.title('RMUA19 Keyboard Teleop')
        self.root.geometry('420x220')
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.root.bind('<KeyPress>', self.on_key_press)
        self.root.bind('<KeyRelease>', self.on_key_release)

        label = tk.Label(
            self.root,
            text=(
                'Focus this window to control rmua19\n\n'
                'W/S: forward/back\n'
                'A/D: left/right\n'
                'Q/E: yaw left/right\n'
                'R: toggle spin mode\n'
                'Up/Down: adjust yaw speed\n'
                'X: stop all motion\n\n'
                'Release keys to stop manual motion'
            ),
            justify='left',
            padx=20,
            pady=30,
        )
        label.pack(fill='both', expand=True)
        self.root.focus_force()

        self.timer = self.create_timer(0.02, self.publish_command)
        self.get_logger().info('Focus the RMUA19 Keyboard Teleop window to control rmua19.')

    def on_key_press(self, event):
        key = self.normalize_key(event.keysym)
        if key == 'r' and key not in self.pressed_keys:
            self.spin_mode = not self.spin_mode
        elif key == 'Up' and key not in self.pressed_keys:
            self.yaw_speed = min(self.max_yaw_speed, self.yaw_speed + self.yaw_speed_step)
            self.get_logger().info(f'RMUA19 yaw speed: {self.yaw_speed:.1f}')
        elif key == 'Down' and key not in self.pressed_keys:
            self.yaw_speed = max(self.min_yaw_speed, self.yaw_speed - self.yaw_speed_step)
            self.get_logger().info(f'RMUA19 yaw speed: {self.yaw_speed:.1f}')
        elif key == 'x':
            self.spin_mode = False
            self.pressed_keys.clear()
            self.publisher.publish(Twist())
        self.pressed_keys.add(key)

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
            msg.linear.x += self.linear_speed
        if 's' in self.pressed_keys:
            msg.linear.x -= self.linear_speed
        if 'a' in self.pressed_keys:
            msg.linear.y += self.linear_speed
        if 'd' in self.pressed_keys:
            msg.linear.y -= self.linear_speed
        if self.spin_mode:
            msg.angular.z += self.yaw_speed
        if 'q' in self.pressed_keys:
            msg.angular.z += self.yaw_speed
        if 'e' in self.pressed_keys:
            msg.angular.z -= self.yaw_speed

        self.publisher.publish(msg)

    def spin_tk(self):
        if self.closed:
            return
        self.root.update_idletasks()
        self.root.update()

    def close(self):
        self.closed = True
        self.spin_mode = False
        self.pressed_keys.clear()
        self.publisher.publish(Twist())
        self.root.destroy()


def main():
    rclpy.init()
    node = Rmua19KeyboardTeleop()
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
