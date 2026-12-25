#!/usr/bin/env python3
"""Keyboard velocity/pose controls and ROS 2 service shortcuts."""
import pygame
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from pavlov_mini_msgs.srv import ConnectServos, SetGait
from rclpy.node import Node


class ManualControlNode(Node):
    def __init__(self):
        super().__init__('manual_velocity_control')
        self.declare_parameter('robot_name', 'pavlov_mini')
        robot = self.get_parameter('robot_name').value
        self.walk_gait = 'walk' if robot in ('bori', 'bori_sim') else 'diagonal_fast'
        pygame.init()
        pygame.display.set_caption('Pavlov Mini manual control')
        self.screen = pygame.display.set_mode((640, 160))
        self.screen.fill((0, 0, 0))
        self.screen.blit(pygame.font.SysFont(None, 24).render('W/S forward, A/D lateral, Q/E turn; U/J height; C/X connect; G/Space gait/stop', True, (255, 255, 255)), (10, 60))
        pygame.display.flip()
        self.pressed = set()
        self.pose = PoseStamped()
        self.pose.pose.orientation.w = 1.0
        self.pose.pose.position.z = 0.15
        self.vel_pub = self.create_publisher(Twist, f'/{robot}/vel_cmd', 10)
        self.pose_pub = self.create_publisher(PoseStamped, f'/{robot}/torso_pose_control', 10)
        self.connect_client = self.create_client(ConnectServos, f'/{robot}/connect_servos')
        self.gait_client = self.create_client(SetGait, f'/{robot}/set_gait')
        self.timer = self.create_timer(0.1, self.update)

    def _call(self, client, request):
        if not client.service_is_ready():
            self.get_logger().warning('Required control service is not ready')
            return
        future = client.call_async(request)
        future.add_done_callback(lambda result: self.get_logger().info('Service request completed') if result.exception() is None else self.get_logger().error(str(result.exception())))

    def update(self):
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                rclpy.shutdown()
                return
            if event.type == pygame.WINDOWFOCUSLOST:
                self.pressed.clear()
            if event.type == pygame.KEYDOWN:
                self.pressed.add(event.key)
                if event.key == pygame.K_c:
                    req = ConnectServos.Request(); req.connect = True; self._call(self.connect_client, req)
                elif event.key == pygame.K_x:
                    req = ConnectServos.Request(); req.connect = False; self._call(self.connect_client, req)
                elif event.key in (pygame.K_g, pygame.K_SPACE):
                    req = SetGait.Request(); req.gait_filename = self.walk_gait if event.key == pygame.K_g else 'stop'; self._call(self.gait_client, req)
            elif event.type == pygame.KEYUP:
                self.pressed.discard(event.key)
        keys = self.pressed
        command = Twist()
        command.linear.x = 0.5 * (int(pygame.K_w in keys) - int(pygame.K_s in keys))
        command.linear.y = 0.5 * (int(pygame.K_a in keys) - int(pygame.K_d in keys))
        command.angular.z = 1.5 * (int(pygame.K_e in keys) - int(pygame.K_q in keys))
        command.linear.z = 0.05 * (int(pygame.K_u in keys) - int(pygame.K_j in keys))
        self.vel_pub.publish(command)
        self.pose.header.stamp = self.get_clock().now().to_msg()
        self.pose.header.frame_id = 'ground'
        self.pose_pub.publish(self.pose)

    def destroy_node(self):
        pygame.quit()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ManualControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
