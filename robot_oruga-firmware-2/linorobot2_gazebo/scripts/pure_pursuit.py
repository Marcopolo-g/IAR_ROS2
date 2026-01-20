#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from tf2_ros import Buffer, TransformListener
from tf2_geometry_msgs import do_transform_pose

class PurePursuitController(Node):
    def __init__(self):
        super().__init__('pure_pursuit_node')

        # --- PARÁMETROS ---
        self.velocidad_constante = 0.65  # m/s
        self.lookahead_distance = 1.0   # Distancia virtual objetivo (ajustar si oscila)
        self.distancia_llegada = 0.2    # Margen de error para decir "Llegué"

        # --- VARIABLES DE ESTADO ---
        self.goal_pose = None  # Aquí guardaremos el objetivo

        # --- TF (TRANSFORMADAS) ---
        # En C esto sería gestionar matrices 4x4 manualmente.
        # En ROS, el Buffer almacena la historia de posiciones (tf) 
        # y el Listener las escucha en segundo plano.
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- COMUNICACIÓN ---
        # Escuchamos el botón "2D Goal Pose" de RViz
        self.sub_goal = self.create_subscription(
            PoseStamped,
            '/goal_pose',
            self.goal_callback,
            10
        )
        
        self.pub_vel = self.create_publisher(Twist, '/cmd_vel', 10)

        # Bucle de control a 20Hz (0.05s)
        self.timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info('--- PURE PURSUIT LISTO: Marca un punto en RViz ---')

    def goal_callback(self, msg):
        self.get_logger().info('Nuevo objetivo recibido. Calculando ruta...')
        self.goal_pose = msg

    def control_loop(self):
        # Si no hay objetivo, paramos
        if self.goal_pose is None:
            return

        try:
            # 1. BUSCAR TRANSFORMADA (La magia de ROS)
            # Queremos saber dónde está el objetivo (que está en coordenadas 'map')
            # pero visto desde los ojos del robot ('base_link').
            # Esto simplifica las mates: el robot siempre está en (0,0).
            
            transform = self.tf_buffer.lookup_transform(
                'base_link',        # Destino (Robot)
                'map',              # Origen (Mapa/RViz)
                rclpy.time.Time()   # Dame la última posición conocida
            )

            # 2. APLICAR TRANSFORMADA
            # Convertimos el punto global a local
            target_local = do_transform_pose(self.goal_pose.pose, transform)
            
            x = target_local.position.x
            y = target_local.position.y

            # 3. COMPROBAR LLEGADA (Pitágoras)
            distancia = math.hypot(x, y)
            
            if distancia < self.distancia_llegada:
                self.get_logger().info('¡LLEGADA AL DESTINO!')
                self.goal_pose = None
                self.stop_robot()
                return

            # 4. ALGORITMO PURE PURSUIT
            # La curvatura (gamma) es: 2 * y / L^2
            # Donde 'y' es el error lateral y 'L' la distancia al punto (lookahead)
            
            # Nota: En Pure Pursuit puro, L suele ser fijo. Aquí usamos la distancia real
            # para simplificar (se comporta como un controlador proporcional de orientación)
            curvature = 2.0 * y / (distancia**2)
            
            # Velocidad angular w = v * curvature
            cmd = Twist()
            cmd.linear.x = self.velocidad_constante
            cmd.angular.z = self.velocidad_constante * curvature

            # Saturación (Clamp) para que no gire como loco
            cmd.angular.z = max(min(cmd.angular.z, 1.0), -1.0)

            self.pub_vel.publish(cmd)

        except Exception as e:
            # Si el robot aún no se ha localizado o falla la TF, no explotamos.
            self.get_logger().warn(f'Esperando localización... {e}')
            self.stop_robot()

    def stop_robot(self):
        cmd = Twist()
        self.pub_vel.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()