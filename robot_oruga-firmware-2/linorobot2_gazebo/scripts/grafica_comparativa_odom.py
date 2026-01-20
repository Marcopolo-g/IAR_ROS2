import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path # <--- NUEVO PATH: Añadir Path aquí
from geometry_msgs.msg import PoseStamped 
import matplotlib.pyplot as plt
import csv
import os
import sys
import signal
from datetime import datetime

class OdomPlotter(Node):
    def __init__(self):
        super().__init__('odom_plotter_node')

        # --- CONFIGURACIÓN DE GUARDADO ---
        self.save_dir = os.path.join(os.getcwd(), 'resultados')
        os.makedirs(self.save_dir, exist_ok=True)
        
        timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        self.csv_filename = os.path.join(self.save_dir, f'datos_trayectoria_{timestamp}.csv')
        self.img_filename = os.path.join(self.save_dir, f'comparativa_odom_imu_real_{timestamp}.png')

        self.saved = False

        # Inicializar CSV
        with open(self.csv_filename, mode='w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(['Timestamp', 'Tipo', 'X', 'Y'])
        
        self.get_logger().info(f'CSV iniciado. Imagen se guardará al final en: {self.img_filename}')

        # --- SUSCRIPCIONES ---
        # Trayectorias
        self.create_subscription(Odometry, '/ground_truth', self.gt_callback, 10)
        self.create_subscription(Odometry, '/odom/unfiltered', self.odom_callback, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.ekf_callback, 10)
        
        # Goals Manuales (Objetivos RViz)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)
        
        # Path Automático (YAML)
        self.create_subscription(Path, '/planned_path', self.path_callback, 10) # <--- NUEVO PATH

        # Listas de datos
        self.gt_x, self.gt_y = [], []
        self.odom_x, self.odom_y = [], []
        self.ekf_x, self.ekf_y = [], []
        
        # Lista para los Goals Manuales
        self.goals_x, self.goals_y = [], []
        
        # Lista para el Path (YAML)
        self.path_x, self.path_y = [], [] # <--- NUEVO PATH

        # Configuración gráfica
        plt.ion()
        self.fig, self.ax = plt.subplots()
        self.setup_plot_style()

        # Captura de señales de cierre
        signal.signal(signal.SIGINT, self.signal_handler)
        signal.signal(signal.SIGTERM, self.signal_handler)

    def setup_plot_style(self):
        self.ax.set_title("Comparativa de Navegación: Efecto del Derrape vs corrección IMU")
        self.ax.set_xlabel("X [m]")
        self.ax.set_ylabel("Y [m]")
        self.ax.grid(True)
        self.ax.axis('equal')

    def save_data(self, tipo, x, y):
        with open(self.csv_filename, mode='a', newline='') as file:
            writer = csv.writer(file)
            writer.writerow([datetime.now().time(), tipo, x, y])

    # --- CALLBACKS DE TRAYECTORIAS ---
    def gt_callback(self, msg):
        self.gt_x.append(msg.pose.pose.position.x)
        self.gt_y.append(msg.pose.pose.position.y)
        self.update_plot()

    def odom_callback(self, msg):
        self.odom_x.append(msg.pose.pose.position.x)
        self.odom_y.append(msg.pose.pose.position.y)
        self.save_data('Odom_Sin_IMU', msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.update_plot()

    def ekf_callback(self, msg):
        self.ekf_x.append(msg.pose.pose.position.x)
        self.ekf_y.append(msg.pose.pose.position.y)
        self.save_data('EKF_Con_IMU', msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.update_plot()

    # --- CALLBACK DE GOALS MANUALES ---
    def goal_callback(self, msg):
        x = msg.pose.position.x
        y = msg.pose.position.y
        self.goals_x.append(x)
        self.goals_y.append(y)
        self.save_data('GOAL_MANUAL', x, y)
        self.get_logger().info(f'🎯 Nuevo Goal Manual: ({x:.2f}, {y:.2f})')
        self.update_plot()

    # --- CALLBACK DEL PATH (YAML) ---
    def path_callback(self, msg):
        # Sobrescribimos la lista porque el path se publica entero cada vez
        self.path_x = [pose.pose.position.x for pose in msg.poses]
        self.path_y = [pose.pose.position.y for pose in msg.poses]
        
        # Opcional: Guardar en CSV solo la primera vez o si cambia
        self.get_logger().info(f'🗺️ Path recibido con {len(self.path_x)} puntos')
        self.update_plot()

    def update_plot(self):
        self.ax.clear()
        self.setup_plot_style()
        self.ax.set_title(f"Nav: Derrape vs IMU - {datetime.now().strftime('%H:%M:%S')}")
        
        # 1. Path del YAML (Pintar PRIMERO para que quede al fondo)
        if self.path_x:
            # c*-- = Color Cian, Estrella, Línea discontinua
            self.ax.plot(self.path_x, self.path_y, 'c*--', markersize=10, label='Path YAML', alpha=0.6) 

        # 2. Trayectorias
        self.ax.plot(self.gt_x, self.gt_y, 'k--', label='Ground Truth', linewidth=2)
        self.ax.plot(self.odom_x, self.odom_y, 'r-', label='Odom (Sin IMU)', alpha=0.7)
        self.ax.plot(self.ekf_x, self.ekf_y, 'g-', label='EKF (Con IMU)', linewidth=2)
        
        # 3. Goals Manuales (Estrellas Azules Grandes)
        if self.goals_x:
            self.ax.plot(self.goals_x, self.goals_y, 'b*', markersize=14, label='Goals Manuales', zorder=5)

        self.ax.legend()
        plt.draw()
        plt.pause(0.001)

    def save_final_graph(self):
        if self.saved: return
        self.saved = True
        self.get_logger().info('⚠️ GENERANDO GRÁFICA FINAL... NO CERRAR AÚN.')
        
        plt.ioff()
        self.ax.clear()
        self.setup_plot_style()
        self.ax.set_title(f"Resultado Final - {datetime.now().strftime('%Y-%m-%d %H:%M')}")
        
        # Repintar todo para la foto final
        if self.path_x:
            self.ax.plot(self.path_x, self.path_y, 'c*--', markersize=10, label='Path YAML', alpha=0.6)

        self.ax.plot(self.gt_x, self.gt_y, 'k--', label='Ground Truth', linewidth=2)
        self.ax.plot(self.odom_x, self.odom_y, 'r-', label='Odom (Sin IMU)', alpha=0.7)
        self.ax.plot(self.ekf_x, self.ekf_y, 'g-', label='EKF (Con IMU)', linewidth=2)
        
        if self.goals_x:
            self.ax.plot(self.goals_x, self.goals_y, 'b*', markersize=14, label='Goals Manuales', zorder=5)
            
        self.ax.legend()

        try:
            self.fig.savefig(self.img_filename, dpi=300)
            self.get_logger().info(f'✅ GRÁFICA GUARDADA: {self.img_filename}')
        except Exception as e:
            self.get_logger().error(f'❌ ERROR AL GUARDAR: {str(e)}')

    def signal_handler(self, sig, frame):
        self.save_final_graph()
        rclpy.shutdown()
        plt.close('all')
        sys.exit(0)

def main(args=None):
    rclpy.init(args=args)
    node = OdomPlotter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.save_final_graph()
    finally:
        if not node.saved:
            node.save_final_graph()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()