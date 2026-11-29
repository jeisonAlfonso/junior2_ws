# hoopbot_description

HoopBot v4 en ROS 2 Jazzy + Gazebo Harmonic: el robot recolector de rebotes (chasis, brazo de 4 ejes y garra de 3 dedos) y la canasta lanzadora, armados **pieza por pieza** a partir de la *Especificación de fabricación Rev A* y del *Diseño CAD v1*, sobre una cancha de baloncesto FIBA.

Trae el ciclo completo de la sección 3.3: el robot recoge el balón, lo lleva a la canasta y lo suelta en el embudo, y la canasta gira hacia el jugador y se lo pasa. También trae SLAM (slam_toolbox), navegación (Nav2) y planeación del brazo (MoveIt 2, en el paquete `hoopbot_moveit_config`).

![Demo: el HoopBot deja el balón en el embudo y la canasta lo pasa](docs/demo_ciclo_completo.gif)

**Video del ciclo completo:** [docs/demo_ciclo_completo.mp4](docs/demo_ciclo_completo.mp4) (grabado en esta simulación con `nav2.launch.py`, `lanzador.py` y `ciclo_demo.py`, a 2x: el robot ubica el balón con el LiDAR 2D, lo recoge, va a la canasta, la ubica con el Mid-360, sube el balón a 1,10 m y lo suelta en el embudo; la barrera S1 lo detecta, la torreta gira hacia el jugador y lo lanza).

Video corto de la recogida: [docs/demo_hoopbot.mp4](docs/demo_hoopbot.mp4).

| Cancha | Recoger | Transportar | Canasta |
|---|---|---|---|
| ![](docs/01_cancha_general.png) | ![](docs/02_recoger_balon.png) | ![](docs/03_transportar_balon.png) | ![](docs/04_canasta_lanzadora.png) |

| RViz (LiDAR 2D, LiDAR 3D y cámara) | Árbol TF |
|---|---|
| ![](docs/05_rviz.png) | ![](docs/06_arbol_tf.png) |

| SLAM (slam_toolbox) | Nav2 | MoveIt 2 |
|---|---|---|
| ![](docs/07_slam_mapa.png) | ![](docs/08_nav2_ruta.png) | ![](docs/09_moveit.png) |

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
| `config/puente_gz.yaml` | `ros_gz_bridge`: reloj, LiDAR 2D, LiDAR 3D, IMU, cámara RGB-D, la canasta, la barrera S1 y el empujón del pase |
| `config/slam.yaml`, `config/nav2.yaml` | slam_toolbox y Nav2; lo que se cambió de los archivos de ejemplo está marcado con "HoopBot" |
| `maps/cancha.yaml` | Mapa de la cancha hecho con `slam.launch.py` (origen donde aparece el robot, x = −2, y = 0) |
| `launch/display.launch.py` | RViz con sliders, igual que el de `jackal_description` |
| `launch/gazebo.launch.py` | Gazebo + robot + canasta + puente + controladores + Mid-360 aplanado (`/scan_360`) + RViz |
| `launch/slam.launch.py` | Lo de arriba + slam_toolbox + RViz con el mapa |
| `launch/nav2.launch.py` | Lo de arriba + Nav2 (AMCL sobre `maps/cancha.yaml`, planner, MPPI) + RViz |
| `scripts/lanzador.py` | La canasta: gira la torreta hacia el jugador, prende los volantes y pasa el balón |
| `scripts/ciclo_demo.py` | El ciclo completo del robot (recoger, llevar, depositar y pedir el pase) |
| `../hoopbot_moveit_config` | MoveIt 2: SRDF con el grupo `brazo` (J1..J4, punta `balon_tcp`), la garra y las poses de la tabla 7.3 |
| `tools/` | Los scripts que generan mallas y xacro (`piezas.py` tiene todas las cotas) |

Convenciones: X adelante, Y izquierda, Z arriba. `base_footprint` en el piso bajo el eje de las ruedas, `base_link` 0,100 m arriba. Masas del CAD v1 (robot 35,3 kg, canasta 16,9 kg); inercias calculadas de cada malla con esa masa; colisiones con cajas, cilindros y esferas para que Gazebo vaya rápido.

## Cómo correrlo

1. Dependencias (una sola vez):

   ```bash
   sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
     ros-jazzy-urdf-launch ros-jazzy-joint-state-publisher-gui ros-jazzy-xacro \
     ros-jazzy-teleop-twist-keyboard ros-jazzy-pointcloud-to-laserscan \
     ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-moveit
   ```

2. Compilar:

   ```bash
   cd ~/junior2_ws
   colcon build --packages-select hoopbot_description hoopbot_moveit_config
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

Tópicos de sensores: `/scan` (LiDAR 2D, 180°), `/lidar3d/points` (Mid-360), `/scan_360` (Mid-360 aplanado, de 0,25 a 2,5 m de alto), `/imu`, `/camara/image`, `/camara/depth_image`, `/camara/points`, `/camara/camera_info`, `/canasta/camara/image`, `/canasta/barrera_s1`.

8. El pase de la canasta (con la simulación corriendo y un balón en la cámara de la canasta):

   ```bash
   ros2 run hoopbot_description lanzador.py --ros-args -p use_sim_time:=true
   # x, y del jugador en la cancha. No lanza si está a menos de 2 m o si no hay balón (S1)
   ros2 topic pub --once /canasta/pase geometry_msgs/msg/Point "{x: 7.0, y: -3.0}"
   ```

   Como dice la sección 15.6, no se simula el contacto con los volantes: la barrera S1 (una cámara lógica en el techo del túnel) dice qué balón está en la cámara, la torreta gira, los volantes toman la consigna de la tabla 8.2 y al balón se le da la velocidad de salida con un empujón (de 2 m/s a 2 m del jugador hasta 6 m/s a 12 m).

## SLAM, Nav2 y MoveIt 2

**SLAM** (hacer el mapa):

```bash
ros2 launch hoopbot_description slam.launch.py
# en otra terminal, maneja con teleop por toda la cancha y guarda el mapa:
ros2 run nav2_map_server map_saver_cli -f ~/junior2_ws/src/hoopbot_description/maps/cancha
```

Usa el Mid-360 aplanado (`/scan_360`, 360° y 40 m) porque el coliseo es grande y el LiDAR 2D solo ve 180° al frente y 12 m. El LiDAR 2D queda para los costmaps y el `collision_monitor`.

**Nav2** (navegar en el mapa):

```bash
ros2 launch hoopbot_description nav2.launch.py
```

En RViz usa *2D Goal Pose*. AMCL arranca en (0, 0) porque el mapa se hizo con el robot apareciendo en x = −2, y = 0; si lo pones en otro lado, ubícalo con *2D Pose Estimate*. Límites: 1,5 m/s adelante (el driver corta en 2,5), 0,3 m/s en reversa, 2 m/s² de aceleración y 3 m/s² de frenado; huella de 810 × 670 mm.

**Ciclo completo** (con `nav2.launch.py` corriendo, en dos terminales más):

```bash
ros2 run hoopbot_description lanzador.py --ros-args -p use_sim_time:=true
ros2 run hoopbot_description ciclo_demo.py --ros-args -p use_sim_time:=true
```

El robot se ubica con AMCL, va por `balon_1`, lo ubica con el LiDAR 2D (a 41 mm del piso el balón se ve como un círculo de 9 cm de radio), lo recoge, llega a la canasta por fuera del corredor de pase, ubica el eje de la canasta con el Mid-360 (el aro del embudo se ve como un arco; en el robot real esto lo hacen los AprilTag), se para a 0,80 m del eje, sube el balón a 1,10 m y lo suelta en el embudo; después se retira y la canasta se lo pasa al jugador en (7, −3). Para las maniobras finas usa la odometría a partir de la última corrección de AMCL, porque AMCL salta unos centímetros. Dónde están el balón y el jugador se le dice por parámetros (`balon_x`, `balon_y`, `jugador_x`, `jugador_y`).

**MoveIt 2** (planear el brazo):

```bash
ros2 launch hoopbot_moveit_config moveit.launch.py
```

En el panel *MotionPlanning* deja *Planning Group* en `brazo`, elige en *Goal State* una pose (`transportar`, `recoger_cerca`, `recoger_lejos`, `depositar`, `plegado`) o arrastra la esfera del balón, y dale *Plan & Execute*: la trayectoria la ejecuta el `brazo_controller` en Gazebo. Como el brazo tiene 4 ejes, la IK (KDL) resuelve solo la posición del balón.

## Revisar las piezas en Blender

Los STL de `meshes/` están en metros y cada uno en el marco de su link (centrado en la pieza). Para verlos **ya ensamblados** corre `python3 tools/build.py /ruta/salida` (pide `pip install trimesh shapely mapbox_earcut scipy`): deja en `/ruta/salida/robot` y `/ruta/salida/canasta` una copia de cada pieza en su posición, más `robot_completo.stl` y `canasta_completo.stl`. En Blender: *File > Import > STL*, escala 1.

## Si cambias una cota

Todas las medidas están en `tools/piezas.py` (en mm, con el código del plano). Cambia ahí y corre `python3 tools/build.py`: se regeneran las mallas, las masas, las inercias y los xacro de `urdf/robot/` y `urdf/canasta/`. La cancha sale de `tools/cancha.py`.

## Lo que falta (siguiente paso)

- **Ver el balón y al jugador**: el ciclo recibe sus posiciones por parámetros; falta detectarlos con la cámara y el LiDAR.
- **Corredor de pase en Nav2**: no está como zona prohibida porque cambia con la dirección del jugador; va en un nodo que lea `/canasta/pase` y lo ponga como obstáculo en el costmap.
- **Seguridad por distancia** (sección 2.2): un nodo que baje la velocidad según la persona más cercana.
- **Barreras S2 y S3 de la canasta**, el separador y el empujador (en la simulación el pase sale con el empujón de la 15.6).
- No se modelaron por pequeñas: topes A-12, pasadores G-10, microinterruptores K-22, casquillos C-21, eje K-25E y rodamientos K-35B. Las cotas que los documentos no daban están marcadas "aprox" en `tools/piezas.py`.
