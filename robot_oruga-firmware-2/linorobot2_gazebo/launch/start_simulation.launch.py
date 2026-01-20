import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():
    
    # --- 1. CONFIGURACIÓN DE ENTORNO ---
    os.environ['LC_NUMERIC'] = 'en_US.UTF-8'
    os.environ['LANG'] = 'en_US.UTF-8'
    
    env_base = SetEnvironmentVariable('LINOROBOT2_BASE', '4wd')
    env_laser = SetEnvironmentVariable('LINOROBOT2_LASER_SENSOR', 'rplidar')
    env_depth = SetEnvironmentVariable('LINOROBOT2_DEPTH_SENSOR', '')
    
    env_locale_1 = SetEnvironmentVariable('LC_NUMERIC', 'en_US.UTF-8')
    env_locale_2 = SetEnvironmentVariable('LANG', 'en_US.UTF-8')

    # --- 2. RUTAS DE PAQUETES ---
    gazebo_pkg = FindPackageShare('linorobot2_gazebo')
    nav_pkg = FindPackageShare('linorobot2_navigation')
    base_pkg = FindPackageShare('linorobot2_base')
    
    # --- 3. ARCHIVOS DE CONFIGURACIÓN ---
    world_file = PathJoinSubstitution([gazebo_pkg, 'worlds', 'warehouse.world'])
    map_file = PathJoinSubstitution([nav_pkg, 'maps', 'playground.yaml'])
    ekf_config_file = PathJoinSubstitution([base_pkg, 'config', 'ekf.yaml'])

    # Fix para los modelos de Gazebo
    install_dir = os.environ.get('AMENT_PREFIX_PATH', '').split(':')[0]
    linorobot_models = os.path.join(install_dir, 'share', 'linorobot2_gazebo', 'models')
    if 'GAZEBO_MODEL_PATH' in os.environ:
        os.environ['GAZEBO_MODEL_PATH'] += os.pathsep + linorobot_models
    else:
        os.environ['GAZEBO_MODEL_PATH'] = linorobot_models

    # --- 4. DEFINICIÓN DE NODOS ---

    # A. Gazebo
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([gazebo_pkg, '/launch/gazebo.launch.py']),
        launch_arguments={'world': world_file}.items()
    )

    # B. Nodo EKF (Fusión de sensores)
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            ekf_config_file,
            {'use_sim_time': True}
        ]
    )

    # C. Map Server
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'use_sim_time': True}, 
                    {'yaml_filename': map_file}]
    )

    # D. Lifecycle Manager
    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[{'use_sim_time': True},
                    {'autostart': True},
                    {'node_names': ['map_server']}]
    )

    # E. TF Estático (Map -> Odom)
    tf_map_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_map_odom',
        arguments = ['0', '0', '0', '0', '0', '0', 'map', 'odom']
    )

    # F. RViz
    rviz_config_file = PathJoinSubstitution([gazebo_pkg, 'rviz', 'view_urdf.rviz'])
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file]  
    )
    
    # --- CONTROLADORES Y SPAWNERS ---
    
    joint_state_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen'
    )

    left_effort_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['left_side_effort_controller'],
        output='screen'
    )

    right_effort_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['right_side_effort_controller'],
        output='screen'
    )
    
    # --- TUS SCRIPTS PERSONALIZADOS ---

    # G. PID DRIVER
    pid_driver_node = Node(
        package='linorobot2_gazebo',
        executable='pid_driver.py',
        name='pid_driver',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    # H. Pure Pursuit V17
    pure_pursuit_node = Node(
        package='linorobot2_gazebo',
        executable='pure_pursuit_aggressive.py',
        name='pure_pursuit_node',
        output='screen'
    )
    
    # I. Publicador de Odometría (Ruedas)
    odom_publisher_node = Node(
        package='linorobot2_gazebo',
        executable='odom_publisher.py',
        name='odom_publisher',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    # J. Gráfica 1: Comparativa Odometría (Original)
    plotter_node = ExecuteProcess(
        cmd=['python3', 'grafica_comparativa_odom.py'], 
        output='screen',
        cwd=os.path.join(os.getenv('HOME'), 'oruga_humble_ws/src/robot_oruga/linorobot2_gazebo/scripts')
    )

    # K. Gráfica 2: Debug PID + Torque (Original)
    debug_plotter_node = ExecuteProcess(
        cmd=['ros2', 'run', 'linorobot2_gazebo', 'debug_plotter.py'],
        output='screen'
    ) 

    # L. Gráfica 3: NUEVA (Pure Pursuit Telemetry)
    # MODIFICADO: Usamos la ruta directa para evitar problemas si no está compilado/instalado
    pure_pursuit_script_path = os.path.join(
        os.getenv('HOME'), 
        'oruga_humble_ws/src/robot_oruga/linorobot2_gazebo/scripts/pure_pursuit_plotter.py'
    )
    
    pure_pursuit_plotter = ExecuteProcess(
        cmd=['python3', pure_pursuit_script_path],
        output='screen'
    )
    

    # --- LISTA FINAL DE EJECUCIÓN ---
    return LaunchDescription([
        env_locale_1, 
        env_locale_2,
        env_base,
        env_laser,
        env_depth,
        
        # Simulación y Estado
        gazebo_launch,
        joint_state_spawner,
        left_effort_spawner,
        right_effort_spawner,

        # Navegación y Localización
        ekf_node,
        map_server_node,
        lifecycle_manager_node,
        tf_map_odom,
        
        # Visualización
        rviz_node,
        
        # Tus Nodos
        pid_driver_node,
        odom_publisher_node,
        pure_pursuit_node,
        
        # Gráficas (Las 3 juntas)
        plotter_node,
        debug_plotter_node, 
        pure_pursuit_plotter 
    ])