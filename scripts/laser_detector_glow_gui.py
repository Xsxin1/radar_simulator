#!/usr/bin/env python3

import tkinter as tk

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class LaserDetectorGlowGui(Node):
    def __init__(self):
        super().__init__('laser_detector_glow_gui')
        self.publisher = self.create_publisher(String, '/drone/laser_detector_glow', 10)
        self.closed = False
        self.current_state = tk.StringVar(value='off')

        self.root = tk.Tk()
        self.root.title('Laser Detector Glow')
        self.root.geometry('300x260')
        self.root.resizable(False, False)
        self.root.protocol('WM_DELETE_WINDOW', self.close)

        title = tk.Label(self.root, text='Laser Detector Glow', font=('Sans', 16, 'bold'))
        title.pack(pady=(16, 8))

        self.status = tk.Label(self.root, text='Current: off', font=('Sans', 12))
        self.status.pack(pady=(0, 12))

        buttons = tk.Frame(self.root)
        buttons.pack(fill='both', expand=True, padx=24)

        self.add_button(buttons, '暗白 / Off', 'off', '#404040', 'white')
        self.add_button(buttons, '红色 / Red', 'red', '#d82424', 'white')
        self.add_button(buttons, '蓝色 / Blue', 'blue', '#1f65ff', 'white')
        self.add_button(buttons, '紫色 / Purple', 'purple', '#9b28ff', 'white')

        self.publish_state('off')

    def add_button(self, parent, text, state, background, foreground):
        button = tk.Button(
            parent,
            text=text,
            height=2,
            bg=background,
            fg=foreground,
            activebackground=background,
            activeforeground=foreground,
            command=lambda: self.publish_state(state),
        )
        button.pack(fill='x', pady=5)

    def publish_state(self, state):
        msg = String()
        msg.data = state
        self.publisher.publish(msg)
        self.current_state.set(state)
        self.status.config(text=f'Current: {state}')
        self.get_logger().info(f'Laser detector glow: {state}')

    def spin_tk(self):
        if self.closed:
            return
        self.root.update_idletasks()
        self.root.update()

    def close(self):
        self.closed = True
        self.root.destroy()


def main():
    rclpy.init()
    node = LaserDetectorGlowGui()
    try:
        while rclpy.ok() and not node.closed:
            rclpy.spin_once(node, timeout_sec=0.01)
            node.spin_tk()
    except KeyboardInterrupt:
        pass
    finally:
        if not node.closed:
            node.root.destroy()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
