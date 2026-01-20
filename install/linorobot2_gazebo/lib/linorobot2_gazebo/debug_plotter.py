#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
import matplotlib.pyplot as plt
import numpy as np
from collections import deque
import time
import os
from datetime import datetime

class ControlDebugger(Node):
    def __init__(self):
        super().__init__('control_debugger_plot')
        
        # --- CONFIGURACIÓN FÍSICA Y MEMORIA ---
        self.window_size = 6000 # 10 minutos a 10Hz
        self.wheel_radius = 0.07162
        self.track_width = 0.45 # Ajusta según tu robot
        self.start_time = time.time()
        self.save_dir = '/home/ale/oruga_humble_ws/src/robot_oruga/linorobot2_gazebo/scripts/resultados'
        
        # Buffers de datos
        self.times = deque(maxlen=self.window_size)
        self.targets_x = deque(maxlen=self.window_size)
        self.actuals_x = deque(maxlen=self.window_size)
        self.targets_z = deque(maxlen=self.window_size)
        self.actuals_z = deque(maxlen=self.window_size)
        self.torques_L = deque(maxlen=self.window_size)
        self.torques_R = deque(maxlen=self.window_size)
        
        # Variables actuales
        self.cur_target_x = 0.0
        self.cur_target_z = 0.0
        self.cur_actual_x = 0.0
        self.cur_actual_z = 0.0
        self.cur_torque_L = 0.0
        self.cur_torque_R = 0.0

        # Suscripciones
        self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        self.create_subscription(JointState, 'joint_states', self.joint_callback, 10)
        self.create_subscription(Float64MultiArray, '/left_side_effort_controller/commands', self.torque_L_callback, 10)
        self.create_subscription(Float64MultiArray, '/right_side_effort_controller/commands', self.torque_R_callback, 10)

        # Timer (10Hz)
        self.create_timer(0.1, self.update_plot)

        # --- CONFIGURACIÓN DE PLOT (3 Subplots) ---
        plt.ion()
        self.fig, (self.ax1, self.ax2, self.ax3) = plt.subplots(3, 1, sharex=True, figsize=(12, 12))
        
        # SUBPLOT 1: Velocidad Lineal (X)
        self.ln_tx, = self.ax1.plot([], [], 'b--', label='Target X (m/s)', linewidth=2)
        self.ln_ax, = self.ax1.plot([], [], 'r-', label='Real X (m/s)', linewidth=1.5)
        self.ax1.set_ylabel('Lineal (m/s)')
        self.ax1.set_title('Análisis de Control Integral (Oruga)')
        self.ax1.legend(loc='upper left')
        self.ax1.grid(True)

        # SUBPLOT 2: Velocidad Angular (Z)
        self.ln_tz, = self.ax2.plot([], [], 'b--', label='Target Z (rad/s)', linewidth=2)
        self.ln_az, = self.ax2.plot([], [], 'r-', label='Real Z (rad/s)', linewidth=1.5)
        self.ax2.set_ylabel('Angular (rad/s)')
        self.ax2.legend(loc='upper left')
        self.ax2.grid(True)

        # SUBPLOT 3: Torques
        self.ln_tl, = self.ax3.plot([], [], 'g-', label='Torque Izq (Nm)', alpha=0.7)
        self.ln_tr, = self.ax3.plot([], [], 'm-', label='Torque Der (Nm)', alpha=0.7)
        self.ax3.set_ylabel('Esfuerzo (Nm)')
        self.ax3.set_xlabel('Tiempo (s)')
        self.ax3.legend(loc='upper left')
        self.ax3.grid(True)

    def cmd_callback(self, msg):
        self.cur_target_x = msg.linear.x
        self.cur_target_z = msg.angular.z

    def joint_callback(self, msg):
        try:
            idxs_L = [i for i, n in enumerate(msg.name) if 'left' in n]
            idxs_R = [i for i, n in enumerate(msg.name) if 'right' in n]
            
            vel_L = (sum([msg.velocity[i] for i in idxs_L]) / len(idxs_L)) * self.wheel_radius
            vel_R = (sum([msg.velocity[i] for i in idxs_R]) / len(idxs_R)) * self.wheel_radius
            
            self.cur_actual_x = (vel_R + vel_L) / 2.0
            self.cur_actual_z = (vel_R - vel_L) / self.track_width
        except: pass

    def torque_L_callback(self, msg):
        try: self.cur_torque_L = msg.data[0]
        except: pass

    def torque_R_callback(self, msg):
        try: self.cur_torque_R = msg.data[0]
        except: pass

    def update_plot(self):
        t = time.time() - self.start_time
        self.times.append(t)
        self.targets_x.append(self.cur_target_x)
        self.actuals_x.append(self.cur_actual_x)
        self.targets_z.append(self.cur_target_z)
        self.actuals_z.append(self.cur_actual_z)
        self.torques_L.append(self.cur_torque_L)
        self.torques_R.append(self.cur_torque_R)

        # Actualizar líneas
        self.ln_tx.set_data(self.times, self.targets_x)
        self.ln_ax.set_data(self.times, self.actuals_x)
        self.ln_tz.set_data(self.times, self.targets_z)
        self.ln_az.set_data(self.times, self.actuals_z)
        self.ln_tl.set_data(self.times, self.torques_L)
        self.ln_tr.set_data(self.times, self.torques_R)

        if len(self.times) > 0:
            self.ax3.set_xlim(min(self.times), max(self.times) + 1.0)
            for ax in [self.ax1, self.ax2, self.ax3]:
                ax.relim()
                ax.autoscale_view()

        self.fig.canvas.draw()
        self.fig.canvas.flush_events()

    def save_plot(self):
        if not os.path.exists(self.save_dir): os.makedirs(self.save_dir, exist_ok=True)
        filename = os.path.join(self.save_dir, f"full_debug_{datetime.now().strftime('%H%M%S')}.png")
        plt.savefig(filename)
        self.get_logger().info(f'✅ GRÁFICA GUARDADA: {filename}')

def main(args=None):
    rclpy.init(args=args)
    node = ControlDebugger()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.save_plot()
        node.destroy_node()
        plt.close('all')
        if rclpy.ok(): rclpy.shutdown()

if __name__ == '__main__':
    main()