#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
import yaml
import os

class YamlPathPublisher(Node):
    def __init__(self):
        super().__init__('yaml_path_publisher')
        self.publisher_ = self.create_publisher(Path, '/planned_path', 10)
        self.timer = self.create_timer(1.0, self.publish_path)
        
        # AJUSTA LA RUTA DE TU ARCHIVO AQUÍ
       # Esto convierte el '~' en '/home/ale' automáticamente
        self.yaml_file = os.path.expanduser('~/oruga_humble_ws/src/robot_oruga/linorobot2_gazebo/scripts/ruta.yaml')
        self.get_logger().info(f'Leyendo ruta de: {self.yaml_file}')

    def publish_path(self):
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()

        try:
            with open(self.yaml_file, 'r') as file:
                data = yaml.safe_load(file)
                
                for point in data['path']:
                    pose = PoseStamped()
                    pose.header = msg.header
                    pose.pose.position.x = float(point[0])
                    pose.pose.position.y = float(point[1])
                    pose.pose.orientation.w = 1.0
                    msg.poses.append(pose)
            
            self.publisher_.publish(msg)
            
        except Exception as e:
            self.get_logger().error(f'Error leyendo YAML: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = YamlPathPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()