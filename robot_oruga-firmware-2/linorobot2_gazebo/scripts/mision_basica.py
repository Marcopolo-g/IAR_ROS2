#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, ReliabilityPolicy

class RobotOruga(Node):
    def __init__(self):
        super().__init__('robot_oruga_controller')
        
        # --- CONFIGURACIÓN ---
        self.distancia_seguridad = 1.2  # Metros para empezar a girar
        self.velocidad_avance = 0.2     # Velocidad m/s
        
        # --- SUSCRIPTORES Y PUBLICADORES ---
        # Configuración QoS para que lea el láser del simulador sin fallos
        qos_policy = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        
        self.sub_laser = self.create_subscription(
            LaserScan, 
            '/scan', 
            self.laser_callback, 
            qos_policy
        )
        self.pub_vel = self.create_publisher(Twist, '/cmd_vel', 10)
        
        self.cmd = Twist()
        self.get_logger().info('--- ROBOT ORUGA INICIADO: Modo Exploración ---')

    def laser_callback(self, msg):
        # El láser nos da 360 grados (o más). Miramos solo el frente.
        # Asumimos que el índice 0 es el frente (depende del lidar, a veces es la mitad)
        # Para estar seguros, cogemos un sector central
        
        n_rangos = len(msg.ranges)
        centro = n_rangos // 2 # A veces el centro del array es el frente
        # En muchos lidars de ROS 2, el frente es el inicio del array (0). 
        # Vamos a comprobar el mínimo de todo el frente para no chocar.
        
        # Cogemos un abanico de 20 grados al frente
        rango_vision = 20 
        # Cuidado con índices negativos, python los maneja bien (final del array)
        sector_frente = msg.ranges[0:10] + msg.ranges[-10:] 
        
        # Filtramos infinitos (0.0 en simulacion a veces significa infinito o error)
        distancias_validas = [d for d in sector_frente if d > 0.05]
        
        if not distancias_validas:
            distancia_minima = 99.9 # Si no ve nada, asume libre
        else:
            distancia_minima = min(distancias_validas)

        # --- LÓGICA DE CONTROL (MÁQUINA DE ESTADOS SIMPLE) ---
        if distancia_minima < self.distancia_seguridad:
            # OBSTÁCULO: Girar
            self.cmd.linear.x = 0.0
            self.cmd.angular.z = 0.5 # Gira a la izquierda
            self.get_logger().info(f'Obstáculo a {distancia_minima:.2f}m -> GIRANDO')
        else:
            # LIBRE: Avanzar
            self.cmd.linear.x = self.velocidad_avance
            self.cmd.angular.z = 0.0
            
        self.pub_vel.publish(self.cmd)

def main(args=None):
    rclpy.init(args=args)
    robot = RobotOruga()
    try:
        rclpy.spin(robot)
    except KeyboardInterrupt:
        pass
    finally:
        # Parar el robot al salir
        robot.cmd.linear.x = 0.0
        robot.cmd.angular.z = 0.0
        robot.pub_vel.publish(robot.cmd)
        robot.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()