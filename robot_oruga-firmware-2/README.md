 # Guía de Instalación y Uso del Robot Oruga en ROS 2 Humble

## Instalación del software

Pasos a seguir para la instalación de esta rama y así poder seguir desarrollando código y probar su funcionamiento (no necesario):

* Crear un nuevo workspace llamado `oruga_humble_ws`, el comando a ejecutar será `mkdir ~/oruga_humble_ws`, moverse a ese directorio `cd ~/oruga_humble_ws`

* Crear la carpeta `src` donde meteremos nuestro repositorio. `mkdir src`y nos vamos a `cd src`

* Clonamos la rama firmware-2 `git clone -b firmware-2 https://github.com/Davidcm4/robot_oruga.git`. Si da problemas con la autenticación se puede hacer lo siguiente:

```

sudo apt install gh

gh auth login

```

Hay que escoger la opcion de `github.com` más tarde escoger la opción de `HTTPS` cuando le deis a enter os aparecerá un código de verificación, si le das otra vez a enter se abre en el explorador github aquí teneís que poner el código y ya estareis verificados.

Este paso se  hace para que gh gestione la autenticación de github y no tengáis que poner el usuario y contraseña cada vez que se quiera hacer un cambio.




* Instalamos librerías necesarias para Gazebo, drivers etc:

    ```

    cd ~/oruga_humble_ws

    rosdep update

    rosdep install --from-paths src --ignore-src -r -y

    ```

* Instalamos el mundo de gazebo AWS warehouse:

    ```

    cd ~

    git clone https://github.com/aws-robotics/aws-robomaker-small-warehouse-world.git

    cp -r ~/aws-robomaker-small-warehouse-world/models/* ~/.gazebo/models/

    ```

* Puede que se necesite instalar algún paquete dependiendo de lo que se tenga instalado en el sistema.


* Ahora creamos nuestro entorno de trabajo donde haremos build `colcon build --symlink-install` importante el argumento `--symlink-install` por si queremos actualizar los cambios al utilizar el mismo WS pero distintas ramas.


* Cargamos las variables de entorno nuevas `source install/setup.bash`


## Problemas de programas gazebo y rviz zombies

Seguramente se den problemas al lanzar el programa launch, ya que se abrirán rviz y gazebo, pero al matar la simulación, se quedará corriendo de fondo. Para ello se puede poner unos comandos, para que sea mas cómodo podemos modificar el `.bashrc` de la siguiente forma: `nano ~/.bashr` esto abre tu fichero, nos desplazamos hacia el final y añadimos esto `alias matar='killall -9 gzserver gzclient rviz2 nav2_map_server nav2_planner nav2_controller nav2_bt_navigator lifecycle_manager python3; ros2 daemon stop; echo "todo limpio para relanzar."'` Para que haga efecto teneis que hacer source: `source ~/.bashrc`. A partir de ahora cunado cerreis el rviz y gazebo y se quede con programas zombies tendréis que escribir en la terminal: `matar` y se harán los comando necesarios.


## Ejecutar primer ejemplo

Para poder verificar que todo se ha instalado perfectamente ejecutaremos un script básico donde podemos simular el robot y podremos desde otra terminal controlarlo con teleop.

* Primero cuando se abre una nueva terminal poner siempre:

    ```

    cd ~/oruga_humble_ws

    source install/setup.bash

    ```
	

    

Para poder controlar el Robot necesitamos instalar unos controladores, se intalarán mediante este comando:

```
sudo apt update
```
```

sudo apt install ros-humble-gazebo-ros2-control \
                 ros-humble-ros2-control \
                 ros-humble-ros2-controllers
sudo apt install ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-effort-controllers
```

* Ejecutamos el primer launch donde está el robot `ros2 launch linorobot2_gazebo start_simulation.launch.py`


* Lanzar el nodo de teleop `ros2 run teleop_twist_keyboard teleop_twist_keyboard`

<br>
<br>
<br>


# Simulación y Control del Robot Oruga con Pure Pursuit

Esta sección explica cómo lanzar el entorno de simulación y cómo enviar comandos de navegación al robot utilizando el algoritmo de control Pure Pursuit.


Archivos Clave

Antes de ejecutar, es importante entender qué hace cada uno de estos archivos:


`run_oruga.sh`: Es un script maestro que configura las variables de entorno (LC_NUMERIC, rutas de modelos) antes de lanzar ROS. Es obligatorio usar esto para evitar que Gazebo se cierre inesperadamente por el error de Ogre.


`start_simulation.launch.py`: El lanzador principal. Abre Gazebo (Mundo Warehouse), RViz (con el mapa estático cargado) y el nodo de control.


`pure_pursuit_aggressive.py`: El cerebro del robot. Incluye lógica de "Spin & Go" (girar antes de avanzar), velocidad adaptativa y marcha atrás táctica.


`mandar_robot.py`: Script de utilidad para enviar coordenadas (X, Y, Ángulo) cómodamente desde la terminal.


Iniciar la Simulación

Para garantizar la estabilidad de Gazebo y evitar errores gráficos, NO uses ros2 launch directamente. Utiliza siempre el script maestro que se ha creado.


Abrir una terminal y ejecutar el script de arranque (asegurarse de estar en la ruta correcta) el run_oruga.sh está en scripts junto con el mandar_robot que se usa para mandarle coordenadas por terminal, aunque primero matamos procesos de Gazebo que no se hayan cerrado correctamente



```
killall -9 gzserver gzclient gazebo
cd ~/oruga_humble_ws/src/robot_oruga/linorobot2_gazebo/scripts/

./run_oruga.sh

```

(Nota: Si dice permiso denegado, darle permisos con chmod +x run_oruga.sh)


¿Qué sucederá?


Se cerrarán automáticamente procesos antiguos de ROS/Gazebo para limpiar el sistema.


Se abrirá Gazebo con el robot en el entorno de pruebas.


Se abrirá RViz.


Tras unos 10 segundos, verás en la terminal el mensaje: --- PURE PURSUIT V18 LISTO ---.


Enviar Comandos al Robot ( También se puede hacer desde rviz con el 2D Nav Goal)

Una vez la simulación esté corriendo, abre una segunda terminal para actuar como "Comandante". Usar el script de python para no tener que escribir comandos largos de ROS.


Primero se va al directorio de los scripts:



```

cd ~/oruga_humble_ws/src/robot_oruga/linorobot2_gazebo/scripts/

```

La sintaxis para mandar al robot es: python3 mandar_robot.py [X] [Y] [Ángulo_Opcional]


Ejemplos de uso:


Ir hacia adelante y a la derecha:




```

python3 mandar_robot.py 4 -4

```

Volver al origen (0,0):



```

python3 mandar_robot.py 0 0

```

Ir a un punto y terminar mirando hacia la izquierda (90 grados):



```

python3 mandar_robot.py 2 2 90

```

Lógica de Control (¿Cómo funciona?)

El robot no se mueve ciegamente. El script pure_pursuit_aggressive.py implementa una máquina de estados para llegar al objetivo y evitar los obstáculos.



Solución de Problemas Comunes

Gazebo se cierra solo: Estás lanzando con ros2 launch. Usa

```

./run_oruga.sh.

```


El robot no se mueve: Revisa la terminal de simulación. Si dice ⏳ Esperando transformación TF..., espera unos segundos. Si dice ⛔ OBSTÁCULO, hay algo delante del sensor.


RViz no muestra el mapa: Cambia la configuración "QoS Durability" del mapa a Transient Local en el menú izquierdo de RViz.

# Completar un misión
Para que el robot siga un path predefinido llamado `ruta.yaml` se tendrá que ejecutar un nodo que pública este path. Con el siguiente comando se abre el nodo y el robot empezará a recorrer el path: `python3 ~/oruga_humble_ws/src/robot_oruga/linorobot2_gazebo/scripts/yaml_path_publisher.py`

# Hemos añadido también unos videos que ilustran algunas partes del desarrollo:
-Mision_basica.mp4: El primer algoritmo que se uso para mover el robot de forma autónoma.
-playground.mp4: Video en el que se ilustra el control antes de haber aplicado algunos cambios como la implementación de la IMU o el control a bajo nivel.
-path.mp4: Demostración del seguimiento de una ruta simple con el robot ya en su estado final.
-Prueba_final.mp4: Ruta implementada manualmente para evaluar casos límites de la lógica del robot.

Además para ver los gráficos generados están en la dirección `~/oruga_humble_ws/src/robot_oruga/linorobot2_gazebo/scripts/resultados`
