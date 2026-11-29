# hoopbot_description

HoopBot v4 en ROS 2 Jazzy + Gazebo Harmonic: el robot recolector de rebotes (chasis, brazo de 4 ejes y garra de 3 dedos) y la canasta lanzadora, armados **pieza por pieza** a partir de la *Especificación de fabricación Rev A* y del *Diseño CAD v1*, sobre una cancha de baloncesto FIBA.

![Demo: el HoopBot recoge un balón y se lo lleva](docs/demo_hoopbot.gif)

**Video demo:** [docs/demo_hoopbot.mp4](docs/demo_hoopbot.mp4) (grabado en esta simulación: baja el brazo, cierra la garra, levanta el balón a la pose de transporte y arranca).

| Cancha | Recoger | Transportar | Canasta |
|---|---|---|---|
| ![](docs/01_cancha_general.png) | ![](docs/02_recoger_balon.png) | ![](docs/03_transportar_balon.png) | ![](docs/04_canasta_lanzadora.png) |

| RViz (LiDAR 2D, LiDAR 3D y cámara) | Árbol TF |
|---|---|
| ![](docs/05_rviz.png) | ![](docs/06_arbol_tf.png) |

## Qué trae

| Carpeta | Qué hay |
|---|---|
| `urdf/hoopbot.urdf.xacro` | El robot. Incluye un xacro por subsistema y los une |
| `urdf/robot/` | `chasis`, `electronica`, `ruedas`, `sensores`, `brazo`, `garra` (una llamada al macro `pieza` por cada plano del CAD), `ros2_control` y `gazebo` |
| `urdf/canasta.urdf.xacro` y `urdf/canasta/` | La canasta: `base`, `torreta` (gira), `volantes`, `embudo` y `gazebo` |
| `urdf/comun/pieza.xacro` | El macro `pieza`: link con malla, colisión e inercia + el joint que lo une a su padre |
| `meshes/robot/`, `meshes/canasta/` | 161 STL **en metros**, uno por pieza, en el marco de su link |
| `worlds/cancha.sdf` + `models/` | Cancha FIBA de 28 × 15 m con líneas, zonas, dos tableros con aro a 3,05 m, muros y 6 balones talla 7 |
| `config/controladores.yaml` | `diff_drive_controller`, `brazo_controller` (trayectorias J1..J4), `garra_controller` (3 dedos) |
| `config/puente_gz.yaml` | `ros_gz_bridge`: reloj, LiDAR 2D, LiDAR 3D, IMU, cámara RGB-D y la canasta |
| `launch/display.launch.py` | RViz con sliders, igual que el de `jackal_description` |
| `launch/gazebo.launch.py` | Gazebo + robot + canasta + puente + controladores + RViz |
| `tools/` | Los scripts que generan mallas y xacro (`piezas.py` tiene todas las cotas) |

Convenciones: X adelante, Y izquierda, Z arriba. `base_footprint` en el piso bajo el eje de las ruedas, `base_link` 0,100 m arriba. Masas del CAD v1 (robot 35,3 kg, canasta 16,9 kg); inercias calculadas de cada malla con esa masa; colisiones con cajas, cilindros y esferas para que Gazebo vaya rápido.

## Cómo correrlo

1. Dependencias (una sola vez):

   ```bash
   sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
     ros-jazzy-urdf-launch ros-jazzy-joint-state-publisher-gui ros-jazzy-xacro \
     ros-jazzy-teleop-twist-keyboard
   ```

2. Compilar:

   ```bash
   cd ~/junior2_ws
   colcon build --packages-select hoopbot_description
   source install/setup.bash
   ```

3. Ver el robot en RViz y mover las juntas con los sliders:

   ```bash
   ros2 launch hoopbot_description display.launch.py
   # la canasta:
   ros2 launch hoopbot_description display.launch.py model:=$(ros2 pkg prefix hoopbot_description)/share/hoopbot_description/urdf/canasta.urdf.xacro
   ```

4. Simulación completa en la cancha:

   ```bash
   ros2 launch hoopbot_description gazebo.launch.py
   # opciones: rviz:=false  canasta:=false  headless:=true  x:=-2.0 y:=0.0
   ```

5. Manejarlo con el teclado (otra terminal):

   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
     -p stamped:=true -r cmd_vel:=/diff_drive_controller/cmd_vel
   ```

6. Mover el brazo y la garra (poses de la tabla 7.3 de la especificación):

   ```bash
   # Recoger cerca (balón a 0,55 m del eje de las ruedas)
   ros2 topic pub --once /brazo_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
     "{joint_names: [j1, j2, j3, j4], points: [{positions: [0.0, 0.691, 2.044, 0.407], time_from_start: {sec: 3}}]}"
   # Transportar
   ros2 topic pub --once /brazo_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
     "{joint_names: [j1, j2, j3, j4], points: [{positions: [0.0, -1.171, 2.492, 0.337], time_from_start: {sec: 3}}]}"
   # Garra: 0.26 abre (15°), 0.0 cierra
   ros2 topic pub --once /garra_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.26, 0.26, 0.26]}"
   ```

7. La canasta:

   ```bash
   ros2 topic pub --once /canasta/torreta/cmd_pos std_msgs/msg/Float64 "{data: 1.57}"
   ros2 topic pub --once /canasta/volante_izq/cmd_vel std_msgs/msg/Float64 "{data: 100.0}"
   ```

Tópicos de sensores: `/scan` (LiDAR 2D, 180°), `/lidar3d/points` (Mid-360), `/imu`, `/camara/image`, `/camara/depth_image`, `/camara/points`, `/camara/camera_info`, `/canasta/camara/image`.

## Revisar las piezas en Blender

Los STL de `meshes/` están en metros y cada uno en el marco de su link (centrado en la pieza). Para verlos **ya ensamblados** corre `python3 tools/build.py /ruta/salida` (pide `pip install trimesh shapely mapbox_earcut scipy`): deja en `/ruta/salida/robot` y `/ruta/salida/canasta` una copia de cada pieza en su posición, más `robot_completo.stl` y `canasta_completo.stl`. En Blender: *File > Import > STL*, escala 1.

## Si cambias una cota

Todas las medidas están en `tools/piezas.py` (en mm, con el código del plano). Cambia ahí y corre `python3 tools/build.py`: se regeneran las mallas, las masas, las inercias y los xacro de `urdf/robot/` y `urdf/canasta/`. La cancha sale de `tools/cancha.py`.

## Lo que falta (siguiente paso)

- **SLAM**: `slam_toolbox` con `/scan` (o el LiDAR 3D aplanado con `pointcloud_to_laserscan`).
- **Nav2**: mapa de la cancha, costmaps con los dos LiDAR y el límite de 2,5 m/s.
- **MoveIt 2**: correr el MoveIt Setup Assistant sobre `hoopbot.urdf.xacro` con un grupo `brazo` (J1..J4) y la garra como efector (`balon_tcp`). Los controladores ya están listos para eso.
- **Seguridad por distancia** (sección 2.2): un nodo que baje la velocidad según la persona más cercana.
- **Barreras infrarrojas S1, S2 y S3 de la canasta** y el pase del balón (15.6: se puede simular dándole velocidad al balón).
- No se modelaron por pequeñas: topes A-12, pasadores G-10, microinterruptores K-22, casquillos C-21, eje K-25E y rodamientos K-35B. Las cotas que los documentos no daban están marcadas "aprox" en `tools/piezas.py`.
