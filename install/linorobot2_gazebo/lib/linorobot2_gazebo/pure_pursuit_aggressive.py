#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray 
from tf2_ros import Buffer, TransformListener
import math
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point

def transform_pose(pose, transform):
    from tf2_geometry_msgs import do_transform_pose
    return do_transform_pose(pose, transform)

def normalize_angle(angle):
    while angle > math.pi: angle -= 2.0 * math.pi
    while angle < -math.pi: angle += 2.0 * math.pi
    return angle

class PurePursuitV18(Node):
    def __init__(self):
        super().__init__('pure_pursuit_node')
        
        self.get_logger().info('--- PURE PURSUIT V18 (ANTI-OSCILACIÓN + GRÁFICAS) ---')
        self.marker_pub = self.create_publisher(Marker, '/lookahead_marker', 10)
        self.last_found_index = 0    # Memoria para no volver atrás
        self.path_finished = False # Bandera para saber si hemos acabado
        # --- VELOCIDADES ---
        self.max_speed = 0.65
        self.tunnel_speed = 0.20      
        self.turn_speed_static = 1.0  
        self.goal_tolerance = 0.15
        
        # --- PURE PURSUIT ---
        self.lookahead_base = 0.6
        self.lookahead_gain = 0.7
        self.min_lookahead = 0.3
        
        # --- UMBRALES DE DECISIÓN ---
        self.wall_stop_dist = 0.40    # Distancia de pánico
        self.tunnel_clearance = 0.5   
        
        # VARIABLE DE BLOQUEO (Anti-Oscilación)
        # 0.0 = No bloqueado, 1.0 = Bloqueado Izq, -1.0 = Bloqueado Der
        self.lock_turn_dir = 0.0 
        
        self.goal = None
        
        # Sensores
        self.scan = {
            'front': 10.0, 'left_side': 10.0, 'right_side': 10.0,
            'left_wide': 10.0, 'right_wide': 10.0
        }
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.pub_vel = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_subscription(Path, '/planned_path', self.path_callback, 10)
        self.path_points = [] # Aquí guardaremos la lista del YAML
        self.current_goal_index = 0
        self.last_found_index = 0 # Recuerda dónde nos quedamos
        
        # PUBLICADOR PARA LA GRÁFICA
        self.pub_debug = self.create_publisher(Float32MultiArray, '/pure_pursuit/debug', 10)
        
        self.timer = self.create_timer(0.1, self.control_loop)
    def publish_lookahead_marker(self, x, y):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.type = Marker.SPHERE; marker.action = Marker.ADD
        marker.scale.x = 0.2; marker.scale.y = 0.2; marker.scale.z = 0.2
        marker.color.a = 1.0; marker.color.r = 1.0; marker.color.g = 0.0; marker.color.b = 0.0
        marker.pose.position.x = x; marker.pose.position.y = y
        self.marker_pub.publish(marker)

    def path_callback(self, msg):
        # CORRECCIÓN 1: LÓGICA DE BLOQUEO (LATCHING)
        # Si ya tenemos una ruta activa y no hemos llegado al final, IGNORAMOS nuevas rutas.
        # Esto evita que se reinicie el índice o que el path cambie a mitad de ejecución.
        if len(self.path_points) > 0 and not self.path_finished:
            # Opcional: Si quieres permitir que se actualice la ruta SOLO si cambia drásticamente,
            # haría falta una lógica más compleja. Para tu caso actual, mejor ignorar.
            return 

        self.path_points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        
        # Solo reiniciamos el índice si la ruta estaba vacía o ya habíamos acabado
        self.last_found_index = 0 
        self.path_finished = False
        self.get_logger().info(f'✅ Ruta inicial cargada y bloqueada: {len(self.path_points)} puntos')

    def get_target_from_path(self, robot_x, robot_y):
        if not self.path_points: return None, None
        
        start_index = self.last_found_index
        total_points = len(self.path_points)
        
        # --- AJUSTE CRÍTICO: VENTANA DE BÚSQUEDA ---
        # Antes teníamos 50. Si tus puntos están muy separados, eso es medio circuito.
        # Lo bajamos a 10 o 15. Esto obliga al robot a buscar el punto más cercano
        # SOLO en el tramo inmediato de la ruta.
        search_window = 15 
        
        # Definimos hasta qué índice del array vamos a mirar
        end_search_index = min(start_index + search_window, total_points)

        closest_idx = start_index
        min_dist = float('inf')
        
        # 1. Búsqueda del punto más cercano (restringida)
        for i in range(start_index, end_search_index):
            px, py = self.path_points[i]
            dist = math.hypot(px - robot_x, py - robot_y)
            
            # Buscamos el mínimo
            if dist < min_dist:
                min_dist = dist
                closest_idx = i
        
        # --- PROTECCIÓN ANTI-FINAL ---
        # Si estamos recién empezando (index 0) y el algoritmo quiere saltar 
        # casi al final de golpe, se lo prohibimos.
        if start_index == 0 and closest_idx > total_points - 5:
             self.get_logger().warn("⚠️ INTENTO DE SALTO AL FINAL DETECTADO: Forzando inicio.")
             closest_idx = 0

        # Guardamos memoria
        self.last_found_index = closest_idx
        
        # 2. BUSCAR EL LOOKAHEAD (Zanahoria)
        # Ahora buscamos el objetivo real desde el punto cercano hacia adelante
        target_idx = closest_idx
        
        # También limitamos cuánto puede mirar hacia adelante para el target
        # para que no corte camino en curvas cerradas.
        lookahead_search_limit = min(closest_idx + search_window + 10, total_points)

        for i in range(closest_idx, lookahead_search_limit):
            px, py = self.path_points[i]
            dist_from_robot = math.hypot(px - robot_x, py - robot_y)
            
            if dist_from_robot > self.lookahead_base:
                target_idx = i
                break
            
            # Si llegamos al final del tramo de búsqueda sin encontrar un punto lejos,
            # cogemos el último que miramos.
            if i == lookahead_search_limit - 1:
                target_idx = i
        
        return self.path_points[target_idx]
    '''def get_target_from_path(self, robot_x, robot_y):
        if not self.path_points: return None, None
        
        # 1. Buscar el punto más cercano al robot ahora mismo
        best_idx = 0
        min_dist = 99999.0
        for i, (px, py) in enumerate(self.path_points):
            dist = math.hypot(px - robot_x, py - robot_y)
            if dist < min_dist:
                min_dist = dist
                best_idx = i
        
        # 2. Buscar el objetivo "Lookahead" más adelante en la lista
        # Avanzamos en la lista hasta encontrar un punto que esté a 'lookahead_base' de distancia
        target_idx = best_idx
        for i in range(best_idx, len(self.path_points)):
            px, py = self.path_points[i]
            dist_from_robot = math.hypot(px - robot_x, py - robot_y)
            if dist_from_robot > self.lookahead_base:
                target_idx = i
                break
        
        # Devolvemos las coordenadas de ese punto objetivo
        return self.path_points[target_idx]
    '''

    def goal_cb(self, msg):
        self.goal = msg
        
        # 2. IMPORTANTE: Borramos la ruta automática antigua
        # Para que el robot no intente volver a ella ni piense que ya acabó.
        self.path_points = [] 
        
        # 3. Quitamos el "freno de mano"
        self.path_finished = False 
        
        self.get_logger().info('📍 Objetivo manual recibido desde RViz. Ruta automática borrada.')

    def scan_cb(self, msg):
        def get_min(start_deg, end_deg):
            start_i = int(start_deg if start_deg >= 0 else 360 + start_deg)
            end_i = int(end_deg if end_deg >= 0 else 360 + end_deg)
            if start_i > end_i: 
                segment = msg.ranges[start_i:] + msg.ranges[:end_i]
            else:
                segment = msg.ranges[start_i:end_i]
            valid = [r for r in segment if not math.isinf(r) and not math.isnan(r) and r > 0.05]
            return min(valid, default=10.0)

        self.scan['front'] = get_min(-15, 15)
        self.scan['left_side'] = get_min(15, 60)
        self.scan['right_side'] = get_min(-60, -15)
        self.scan['left_wide'] = get_min(60, 110)
        self.scan['right_wide'] = get_min(-110, -60)

    def control_loop(self):
        cmd = Twist()
        
        # Variables para la gráfica
        current_vel = 0.0
        debug_lookahead = 0.0
        debug_curvature = 0.0
        # Si tenemos una ruta cargada (path_points), calculamos el siguiente
        # punto y lo convertimos en un "Goal" para que el resto del código funcione.
        if hasattr(self, 'path_points') and self.path_points:
            # Si ya hemos terminado, no hacemos nada más que frenar
            if self.path_finished:
                self.pub_vel.publish(Twist()) # Enviar 0.0
                return

            try:
                if self.tf_buffer.can_transform('map', 'base_link', rclpy.time.Time()):
                    trans_map = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
                    rx = trans_map.transform.translation.x
                    ry = trans_map.transform.translation.y

                    # Obtenemos el objetivo
                    gx, gy = self.get_target_from_path(rx, ry)

                    if gx is not None:
                        # VISUALIZACIÓN: Pintamos la bola roja en RViz
                        self.publish_lookahead_marker(gx, gy)

                        # LOGICA DE FINAL DE TRAYECTO
                        # ¿Es este punto el último de la lista?
                        last_x, last_y = self.path_points[-1]
                        
                        # Distancia al punto final absoluto
                        dist_to_end = math.hypot(last_x - rx, last_y - ry)
                        
                        # Si el objetivo actual es el último Y estamos muy cerca (< 20cm)
                        if (gx == last_x and gy == last_y) and dist_to_end < 0.20:
                            self.get_logger().info("🏁 ¡RUTA COMPLETADA! Deteniendo robot.")
                            self.path_finished = True
                            self.goal = None # Borramos el goal
                            self.pub_vel.publish(Twist()) # Frenazo
                            return

                        # Si no hemos llegado, actualizamos el goal para el PID
                        from geometry_msgs.msg import PoseStamped
                        new_goal = PoseStamped()
                        new_goal.header.frame_id = 'map'
                        new_goal.pose.position.x = gx
                        new_goal.pose.position.y = gy
                        new_goal.pose.orientation.w = 1.0
                        self.goal = new_goal

            except Exception as e:
                self.get_logger().warn(f"Error path: {e}")
        
        # LÓGICA DE MOVIMIENTO
        if self.goal:
            try:
                if self.tf_buffer.can_transform('base_link', 'map', rclpy.time.Time()):
                    trans = self.tf_buffer.lookup_transform('base_link', 'map', rclpy.time.Time())
                    target_pose = transform_pose(self.goal.pose, trans)
                    dist_to_goal = math.hypot(target_pose.position.x, target_pose.position.y)
                    heading_error = normalize_angle(math.atan2(target_pose.position.y, target_pose.position.x))
                    
                    # 1. LLEGADA
                    if dist_to_goal < self.goal_tolerance:
                        self.get_logger().info("🏁 LLEGADA")
                        self.goal = None
                        self.pub_vel.publish(Twist())
                        # Resetear bloqueo al llegar
                        self.lock_turn_dir = 0.0
                    
                    else:
                        # CASO A: BLOQUEO FRONTAL (Con Anti-Oscilación)
                        if self.scan['front'] < self.wall_stop_dist:
                            cmd.linear.x = 0.0 
                            
                            # Si NO tenemos una decisión tomada, la tomamos ahora
                            if self.lock_turn_dir == 0.0:
                                if self.scan['left_wide'] > self.scan['right_wide']:
                                    self.lock_turn_dir = 1.0 # Decido Izquierda
                                    self.get_logger().warn("🛑 BLOQUEO -> DECISIÓN: IZQUIERDA (Bloqueada)")
                                else:
                                    self.lock_turn_dir = -1.0 # Decido Derecha
                                    self.get_logger().warn("🛑 BLOQUEO -> DECISIÓN: DERECHA (Bloqueada)")
                            
                            # Aplicar giro según la decisión bloqueada
                            cmd.angular.z = self.turn_speed_static * self.lock_turn_dir

                        # CASO B/C: CAMINO LIBRE
                        else:
                            # ¡IMPORTANTE! Si el frente se libera, reseteamos el bloqueo
                            if self.lock_turn_dir != 0.0:
                                self.lock_turn_dir = 0.0
                                self.get_logger().info("✨ DESBLOQUEADO - Avanzando")

                            # --- MODO TÚNEL ---
                            if self.scan['front'] > self.tunnel_clearance and (self.scan['left_side'] < 0.4 or self.scan['right_side'] < 0.4):
                                cmd.linear.x = self.tunnel_speed
                                center_error = self.scan['left_side'] - self.scan['right_side']
                                cmd.angular.z = center_error * 1.5 
                                cmd.angular.z = max(min(cmd.angular.z, 0.8), -0.8)
                                cmd.angular.z += (heading_error * 0.2)

                            # --- PURE PURSUIT NORMAL ---
                            else:
                                if dist_to_goal < 1.0:
                                    target_speed = 0.25
                                    lookahead = self.min_lookahead
                                else:
                                    target_speed = self.max_speed
                                    lookahead = min(self.lookahead_base + (self.lookahead_gain * self.max_speed), dist_to_goal)
                                
                                debug_lookahead = lookahead 
                                curvature = 2.0 * math.sin(heading_error) / lookahead
                                debug_curvature = curvature 
                                
                                if abs(curvature) > 1.0 and dist_to_goal > 1.0:
                                    target_speed *= 0.6
                                    
                                cmd.linear.x = target_speed
                                cmd.angular.z = curvature * target_speed
                                cmd.angular.z = max(min(cmd.angular.z, 1.0), -1.0)
                                
                                if self.scan['left_side'] < 0.25: cmd.angular.z -= 0.3
                                if self.scan['right_side'] < 0.25: cmd.angular.z += 0.3

                        current_vel = cmd.linear.x
                        self.pub_vel.publish(cmd)
            
            except Exception: pass

        # --- PUBLICAR DATOS PARA GRÁFICA (Siempre, incluso sin Goal) ---
        msg_debug = Float32MultiArray()
        msg_debug.data = [
            float(current_vel),
            float(debug_lookahead),
            float(debug_curvature),
            float(self.scan['left_side']),
            float(self.scan['right_side'])
        ]
        self.pub_debug.publish(msg_debug)

def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitV18()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()