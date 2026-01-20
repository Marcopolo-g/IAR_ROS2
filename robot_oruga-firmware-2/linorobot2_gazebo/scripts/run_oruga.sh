#!/bin/bash
# Limpiar memoria compartida de FastDDS
rm /dev/shm/fastrtps* 2>/dev/null
# 1. MATAR TODO LO VIEJO (Limpieza agresiva)
echo "Limpiando zombies..."
killall -9 gzserver gzclient python3 rviz2 nav2_map_server nav2_lifecycle_manager 2> /dev/null

# 2. FORZAR IDIOMA (Esto es lo que Gazebo necesita)
export LANG=en_US.UTF-8
export LC_ALL=en_US.UTF-8
export LC_NUMERIC=en_US.UTF-8

# 3. ARREGLAR RUTAS DE MODELOS (Para callar los errores rojos y se vean las mallas)
source /opt/ros/humble/setup.bash
source ~/oruga_humble_ws/install/setup.bash
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:~/oruga_humble_ws/install/linorobot2_gazebo/share/linorobot2_gazebo/models
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:~/oruga_humble_ws/install/linorobot2_description/share

# 4. LANZAR
echo "Iniciando simulación..."
ros2 launch linorobot2_gazebo start_simulation.launch.py
