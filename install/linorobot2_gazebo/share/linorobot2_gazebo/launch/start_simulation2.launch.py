import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, TimerAction, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():
    
    # 1. Variables de entorno (Optimizadas)
    # Quitamos cámara para rendimiento, usamos lidar a1
    env_base = SetEnvironmentVariable('LINOROBOT2_BASE', '4wd')
    env_laser = SetEnvironmentVariable('LINOROBOT2_LASER_SENSOR', 'a1')
    env_depth = SetEnvironmentVariable('LINOROBOT2_DEPTH_SENSOR', '')

    # 2. Rutas a paquetes
    gazebo_pkg = FindPackageShare('linorobot2_gazebo')
    slam_pkg = FindPackageShare('slam_toolbox')
    
    # --- MUNDO DE GAZEBO ---
    # Usamos el playground.world que mencionaste en tu archivo
    # Si te da error de "file not found", cambia esto a 'turtlebot3_world.sdf'
    world_file = PathJoinSubstitution([
        gazebo_pkg,
        'worlds',
        'playground.world' 
    ])

    # 3. Lanzar Gazebo (Usando tu archivo gazebo.launch.py)
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([gazebo_pkg, '/launch/gazebo.launch.py']),
        launch_arguments={'world': world_file}.items()
    )

    # 4. Lanzar SLAM (¡ESTO ES LO QUE TE FALTABA PARA VER EL MAPA!)
    # Genera el mapa 2D en tiempo real y la localización
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([slam_pkg, '/launch/online_async_launch.py']),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    # 5. RViz (Limpio)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        # Si tienes una config guardada ponla aquí, si no, se abrirá vacío
        # y tendrás que añadir "Map" y "RobotModel" manualmente la primera vez
    )

    # 6. Tu Script de Control (Pure Pursuit + Evasión)
    # Esperamos 10s a que Gazebo y SLAM arranquen
    mission_node = TimerAction(
        period=10.0, 
        actions=[
            ExecuteProcess(
                cmd=['python3', 'pure_pursuit_aggressive.py'], 
                output='screen',
                cwd=os.path.dirname(os.path.realpath(__file__)) 
            )
        ]
    )

    return LaunchDescription([
        env_base,
        env_laser,
        env_depth,
        gazebo_launch,
        slam_launch,
        rviz_node, 
        mission_node
    ])