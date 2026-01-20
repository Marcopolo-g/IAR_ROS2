#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
import matplotlib
matplotlib.use('TkAgg') 
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.widgets import Button # <--- Para botón manual
import threading
import os
from datetime import datetime

class PursuitPlotter(Node):
    def __init__(self):
        super().__init__('pursuit_plotter')
        self.history_len = 500
        # Buffers
        self.vel_data = []
        self.lookahead_data = []
        self.curv_data = []
        self.left_data = []
        self.right_data = []
        
        self.create_subscription(Float32MultiArray, '/pure_pursuit/debug', self.listener_callback, 10)
        print("--- PLOTTER INICIADO ---")

    def listener_callback(self, msg):
        data = msg.data
        self.vel_data.append(data[0])
        self.lookahead_data.append(data[1])
        self.curv_data.append(data[2])
        self.left_data.append(data[3])
        self.right_data.append(data[4])
        
        if len(self.vel_data) > self.history_len:
            self.vel_data.pop(0)
            self.lookahead_data.pop(0)
            self.curv_data.pop(0)
            self.left_data.pop(0)
            self.right_data.pop(0)

# Referencia global para poder detenerla
ani = None

def save_plot(figure_obj):
    """Lógica centralizada de guardado"""
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    home_dir = os.path.expanduser('~')
    results_dir = os.path.join(home_dir, 'oruga_humble_ws/src/robot_oruga/linorobot2_gazebo/scripts/resultados')
    
    if not os.path.exists(results_dir):
        try:
            os.makedirs(results_dir)
        except OSError:
            pass

    save_path = os.path.join(results_dir, f'pure_pursuit_{timestamp}.png')
    
    try:
        # Guardamos usando el objeto figura directo
        figure_obj.savefig(save_path, dpi=100)
        print(f"\n✅ FOTO GUARDADA CORRECTAMENTE EN:\n{save_path}\n")
    except Exception as e:
        print(f"❌ Error al guardar: {e}")

def on_close(event):
    print("Detectado cierre de ventana. Intentando guardar...")
    # 1. Parar animación para congelar los datos
    if ani is not None:
        ani.event_source.stop()
    
    # 2. Guardar lo que haya en el canvas en ese momento
    save_plot(event.canvas.figure)

def main():
    global ani
    rclpy.init()
    node = PursuitPlotter()
    
    thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    thread.start()
    
    fig = plt.figure(figsize=(14, 10))
    fig.canvas.mpl_connect('close_event', on_close) # <--- Guardado automático al cerrar

    ax1 = fig.add_subplot(2, 2, 1) 
    ax2 = fig.add_subplot(2, 2, 2) 
    ax3 = fig.add_subplot(2, 2, 3) 
    ax4 = fig.add_subplot(2, 2, 4) 

    def animate(i):
        if not node.vel_data: return
        
        # Vel
        ax1.clear()
        ax1.plot(node.vel_data, 'g-', label='Vel (m/s)', linewidth=1.5)
        ax1.set_ylim(-0.1, 0.8)
        ax1.grid(True, linestyle='--', alpha=0.7)
        ax1.legend(loc='upper right')
        ax1.set_title("Velocidad Lineal")

        # Lookahead
        ax2.clear()
        ax2.plot(node.lookahead_data, 'b-', label='L (m)', linewidth=1.5)
        ax2.set_ylim(0.0, 1.5)
        ax2.grid(True, linestyle='--', alpha=0.7)
        ax2.legend(loc='upper right')
        ax2.set_title("Lookahead Dinámico")

        # Curvatura
        ax3.clear()
        ax3.plot(node.curv_data, 'm-', label='Kappa', linewidth=1.5)
        ax3.set_ylim(-3.0, 3.0)
        ax3.grid(True, linestyle='--', alpha=0.7)
        ax3.legend(loc='upper right')
        ax3.set_title("Curvatura")

        # Sensores
        ax4.clear()
        ax4.plot(node.left_data, 'r-', label='Izq', linewidth=1)
        ax4.plot(node.right_data, 'c-', label='Der', linewidth=1)
        ax4.set_ylim(0.0, 2.5)
        ax4.grid(True, linestyle='--', alpha=0.7)
        ax4.legend(loc='upper right')
        ax4.set_title("Distancia Lateral (Túnel)")

    ani = animation.FuncAnimation(fig, animate, interval=100)
    
    plt.tight_layout()
    plt.show()
    
    rclpy.shutdown()

if __name__ == '__main__':
    main()