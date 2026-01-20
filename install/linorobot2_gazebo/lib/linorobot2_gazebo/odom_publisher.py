#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion, TransformStamped
import tf2_ros
import math

class OdomPublisher(Node):
    def __init__(self):
        super().__init__('odom_publisher_node')

        # --- CONFIGURACIÓN DEL ROBOT ---
        self.wheel_separation = 0.35  # Distancia entre orugas
        self.wheel_radius = 0.065     # Radio de la rueda
        
        # Variables de posición acumulada
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        
        self.last_time = self.get_clock().now()

        # Suscripción a las ruedas (Joint States)
        self.create_subscription(JointState, '/joint_states', self.joint_callback, 10)

        # Publicador de la odometría "sucia" (solo ruedas)
        self.odom_pub = self.create_publisher(Odometry, '/odom/unfiltered', 10)
        
        # TF Broadcaster (Opcional, pero útil si quitas el EKF para probar)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        self.get_logger().info('--- PUBLICADOR DE ODOMETRÍA (Ruedas) INICIADO ---')

    def joint_callback(self, msg):
        try:
            # Buscar índices de las ruedas
            idx_fl = msg.name.index('front_left_wheel_joint')
            idx_rl = msg.name.index('rear_left_wheel_joint')
            idx_fr = msg.name.index('front_right_wheel_joint')
            idx_rr = msg.name.index('rear_right_wheel_joint')

            # Calcular velocidad promedio de cada lado (Lado Izq y Lado Der)
            vel_l = (msg.velocity[idx_fl] + msg.velocity[idx_rl]) / 2.0
            vel_r = (msg.velocity[idx_fr] + msg.velocity[idx_rr]) / 2.0

        except ValueError:
            return

        # --- MATEMÁTICAS DE DIFF DRIVE ---
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time

        # Velocidad lineal (v) y angular (w) del robot
        v_linear = (vel_r + vel_l) * self.wheel_radius / 2.0
        v_angular = (vel_r - vel_l) * self.wheel_radius / self.wheel_separation

        # Calcular desplazamiento en este instante (dt)
        delta_x = (v_linear * math.cos(self.th)) * dt
        delta_y = (v_linear * math.sin(self.th)) * dt
        delta_th = v_angular * dt

        # Sumar a la posición global
        self.x += delta_x
        self.y += delta_y
        self.th += delta_th

        # Crear Cuaternio desde Euler (Yaw)
        q = self.euler_to_quaternion(0, 0, self.th)

        # --- PUBLICAR ODOMETRÍA ---
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_footprint"

        # Posición
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = q

        # Velocidad
        odom.twist.twist.linear.x = v_linear
        odom.twist.twist.angular.z = v_angular

        self.odom_pub.publish(odom)

    def euler_to_quaternion(self, roll, pitch, yaw):
        qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
        qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
        qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        return Quaternion(x=qx, y=qy, z=qz, w=qw)

def main(args=None):
    rclpy.init(args=args)
    node = OdomPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()