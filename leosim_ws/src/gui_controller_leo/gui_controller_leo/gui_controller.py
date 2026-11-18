import tkinter as tk

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class GUIController(Node):

    def __init__(self):
        super().__init__('gui_controller')

        self.declare_parameter('cmd_vel_topic', 'cmd_vel')
        self.declare_parameter('linear_speed', 0.2)
        self.declare_parameter('angular_speed', 0.6)
        self.declare_parameter('publish_period_ms', 100)

        self.cmd_vel_topic = self.get_parameter(
            'cmd_vel_topic'
        ).value

        self.linear_speed = self.get_parameter(
            'linear_speed'
        ).value

        self.angular_speed = self.get_parameter(
            'angular_speed'
        ).value

        self.publish_period_ms = self.get_parameter(
            'publish_period_ms'
        ).value

        # Publish velocity commands
        # self.publisher = self.create_publisher(
        #     Twist,
        #     'cmd_vel',
        #     10
        # )
        self.publisher = self.create_publisher(
            Twist,
            self.cmd_vel_topic,
            10
        )

        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

        # Create GUI
        self.root = tk.Tk()
        self.root.title('LeoRover Controller')

        self.create_gui()

        # Publish at 10 Hz
        self.root.after(100, self.publish_command)

        # Stop when the window closes
        self.root.protocol(
            'WM_DELETE_WINDOW',
            self.close_gui
        )

    def create_gui(self):

        forward = tk.Button(self.root, text='Forward', width=12)
        backward = tk.Button(self.root, text='Backward', width=12)
        left = tk.Button(self.root, text='Left', width=12)
        right = tk.Button(self.root, text='Right', width=12)

        stop = tk.Button(
            self.root,
            text='STOP',
            width=12,
            command=self.stop
        )

        forward.grid(row=0, column=1, padx=5, pady=5)
        left.grid(row=1, column=0, padx=5, pady=5)
        stop.grid(row=1, column=1, padx=5, pady=5)
        right.grid(row=1, column=2, padx=5, pady=5)
        backward.grid(row=2, column=1, padx=5, pady=5)

        forward.bind(
            '<ButtonPress-1>',
            # lambda event: self.set_velocity(0.2, 0.0)
            lambda event: self.set_velocity(
                self.linear_speed,
                0.0
            )
        )

        backward.bind(
            '<ButtonPress-1>',
            # lambda event: self.set_velocity(-0.2, 0.0)
            lambda event: self.set_velocity(
                -self.linear_speed,
                0.0
            )
        )

        left.bind(
            '<ButtonPress-1>',
            # lambda event: self.set_velocity(0.0, 0.6)
            lambda event: self.set_velocity(
                0.0,
                self.angular_speed
            )
        )

        right.bind(
            '<ButtonPress-1>',
            # lambda event: self.set_velocity(0.0, -0.6)
            lambda event: self.set_velocity(
                0.0,
                -self.angular_speed
            )
        )

        # Releasing the mouse stops the rover
        self.root.bind(
            '<ButtonRelease-1>',
            lambda event: self.stop()
        )

    def set_velocity(self, linear, angular):
        self.linear_velocity = linear
        self.angular_velocity = angular

    def stop(self):
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

    def publish_command(self):

        msg = Twist()

        msg.linear.x = self.linear_velocity
        msg.angular.z = self.angular_velocity

        self.publisher.publish(msg)

        # Publish again after 100 ms
        # self.root.after(100, self.publish_command)
        self.root.after(
            self.publish_period_ms,
            self.publish_command
        )
    def close_gui(self):

        # Send a final stop command
        self.publisher.publish(Twist())

        self.root.destroy()

    def run(self):
        self.root.mainloop()


def main(args=None):

    rclpy.init(args=args)

    controller = GUIController()

    try:
        controller.run()
    finally:
        controller.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
