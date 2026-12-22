#!/usr/bin/env python3

import threading
import tkinter as tk

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String


PAPER_Z_M = -0.0696
PAPER_Z_TOPIC = '/vision/paper_z'   # Match whatever trajectory_drawer listens to
STATE_TOPIC = '/task/state'


class DrawButtonNode(Node):

    def __init__(self):
        super().__init__('state_selector')

        self.paper_z_pub = self.create_publisher(Float64, PAPER_Z_TOPIC, 10)
        self.state_pub = self.create_publisher(String, STATE_TOPIC, 10)

        self.get_logger().info(
            f'Draw button ready. Will publish z={PAPER_Z_M:.4f} m to {PAPER_Z_TOPIC} '
            f'and DRAWING to {STATE_TOPIC}.'
        )

    def trigger_draw(self):
        # Publish z_draw FIRST so trajectory_drawer has it before state changes
        self.paper_z_pub.publish(Float64(data=PAPER_Z_M))
        self.state_pub.publish(String(data='DRAWING'))

        self.get_logger().info(
            f'Published paper_z={PAPER_Z_M:.4f} m and state=DRAWING'
        )


def main(args=None):
    rclpy.init(args=args)
    node = DrawButtonNode()

    # Run ROS callbacks on a background thread so Tkinter stays responsive
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    root = tk.Tk()
    root.title('Draw Trigger')
    root.geometry('240x120')

    btn = tk.Button(
        root,
        text='DRAW',
        font=('Arial', 18, 'bold'),
        bg='#2e7d32',
        fg='white',
        activebackground='#1b5e20',
        activeforeground='white',
        command=node.trigger_draw,
    )
    btn.pack(expand=True, fill='both', padx=16, pady=16)

    try:
        root.mainloop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()