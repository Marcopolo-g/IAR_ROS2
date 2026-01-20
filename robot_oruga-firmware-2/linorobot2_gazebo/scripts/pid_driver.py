#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
import time

class SkidSteerBrakePID(Node):
    def __init__(self):
        super().__init__('skid_steer_brake_node')

        self.wheel_separation = 0.45  
        self.wheel_radius = 0.07162   
        
        # --- TUNING DE ESTABILIDAD ---
        # Subimos Kp para tener control, pero mantenemos Kd alto para amortiguar
        self.kp = 0.08 #
        self.ki = 0.04   
        self.kd = 0.05 # "El amortiguador" que evita oscilaciones
        
        self.turning_aggressiveness = 2.0
        self.max_effort = 10.0
        self.integral_limit = 1.
        self.stop_threshold = 0.01

        # Memoria de esfuerzo anterior para el Slew Rate (Filtro de patadas)
        self.last_effort_L = 0.0 #
        self.last_effort_R = 0.0 #
        
        # Variables de estado
        self.target_vel_L = 0.0
        self.target_vel_R = 0.0
        self.current_vel_L = 0.0
        self.current_vel_R = 0.0
        
        self.prev_error_L = 0.0
        self.prev_error_R = 0.0
        self.integral_L = 0.0
        self.integral_R = 0.0
        
        self.last_time = time.time()

        # Comunicaciones
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.create_subscription(JointState, 'joint_states', self.joint_states_callback, 10)
        self.pub_left = self.create_publisher(Float64MultiArray, '/left_side_effort_controller/commands', 10)
        self.pub_right = self.create_publisher(Float64MultiArray, '/right_side_effort_controller/commands', 10)

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info('--- PID ESTABILIZADO Y CON FRENADO ACTIVO ---')

    def cmd_vel_callback(self, msg):
        v = msg.linear.x
        w = msg.angular.z * self.turning_aggressiveness
        
        vel_L = (v - (w * self.wheel_separation / 2.0)) / self.wheel_radius
        vel_R = (v + (w * self.wheel_separation / 2.0)) / self.wheel_radius
        
        self.target_vel_L = vel_L
        self.target_vel_R = vel_R

    def joint_states_callback(self, msg):
        try:
            if 'front_left_wheel_joint' in msg.name:
                idx_fl = msg.name.index('front_left_wheel_joint')
                idx_rl = msg.name.index('rear_left_wheel_joint')
                idx_fr = msg.name.index('front_right_wheel_joint')
                idx_rr = msg.name.index('rear_right_wheel_joint')
                
                self.current_vel_L = (msg.velocity[idx_fl] + msg.velocity[idx_rl]) / 2.0
                self.current_vel_R = (msg.velocity[idx_fr] + msg.velocity[idx_rr]) / 2.0
        except ValueError:
            pass

    def calculate_pid(self, target, current, prev_error, integral, dt, last_effort):
        error = target - current
        
        # --- 1. ZONA MUERTA REAL (Crucial para que se quede quieto) ---
        if abs(error) < 0.1:  # Subimos el umbral a 0.1 para filtrar el ruido de Gazebo
            return 0.0, 0.0, 0.0  # Si el error es pequeño, torque cero absoluto
        
        # 2. Proporcional
        p_term = self.kp * error
        
        # 3. Integral con Anti-Windup y limpieza en zona muerta
        integral += error * dt
        integral = max(min(integral, self.integral_limit), -self.integral_limit)
        i_term = self.ki * integral
        
        # 4. Derivativo Amortiguado (Kd = 0.15 para eliminar el serrucho de la gráfica)
        d_term = self.kd * (error - prev_error) / dt
        
        effort = p_term + i_term + d_term
        
        # --- 5. SLEW RATE SUAVE (Para no "vibrar" la IMU) ---
        max_change = 0.15  # Bajamos de 0.2 a 0.15 para máxima suavidad
        delta_effort = effort - last_effort
        
        if abs(delta_effort) > max_change:
            effort = last_effort + (max_change if delta_effort > 0 else -max_change)

        effort = max(min(effort, self.max_effort), -self.max_effort)
        
        return effort, error, integral

    def control_loop(self):
        current_time = time.time()
        dt = current_time - self.last_time
        if dt <= 0: return
        self.last_time = current_time

        # Lógica Izquierda
        if abs(self.target_vel_L) < 0.01 and abs(self.current_vel_L) <= self.stop_threshold:
            effort_L = 0.0
            self.prev_error_L = 0.0
            self.integral_L = 0.0
        else:
            effort_L, self.prev_error_L, self.integral_L = self.calculate_pid(
                self.target_vel_L, self.current_vel_L, 
                self.prev_error_L, self.integral_L, dt, self.last_effort_L
            )
        self.last_effort_L = effort_L # Actualización de memoria

        # Lógica Derecha
        if abs(self.target_vel_R) < 0.01 and abs(self.current_vel_R) <= self.stop_threshold:
            effort_R = 0.0
            self.prev_error_R = 0.0
            self.integral_R = 0.0
        else:
            effort_R, self.prev_error_R, self.integral_R = self.calculate_pid(
                self.target_vel_R, self.current_vel_R, 
                self.prev_error_R, self.integral_R, dt, self.last_effort_R
            )
        self.last_effort_R = effort_R # Actualización de memoria

        # Publicación
        msg_L = Float64MultiArray(); msg_L.data = [effort_L, effort_L]
        self.pub_left.publish(msg_L)
        msg_R = Float64MultiArray(); msg_R.data = [effort_R, effort_R]
        self.pub_right.publish(msg_R)

def main(args=None):
    rclpy.init(args=args)
    node = SkidSteerBrakePID()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()