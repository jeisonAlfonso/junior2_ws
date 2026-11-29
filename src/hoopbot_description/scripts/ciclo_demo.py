#!/usr/bin/env python3
"""Ciclo completo del HoopBot (seccion 3.3 de la especificacion), para la demo en Gazebo.

  1. Va hasta el balon y se detiene con el balon a 0,62 m del eje de las ruedas.
  2. Baja la garra abierta, la cierra y sube el balon a la pose de transporte.
  3. Va a la canasta por fuera del corredor de pase, ubica su eje con el Mid-360 y se para a 0,80 m
     (la especificacion pide de 0,769 a 0,910 m).
  4. Sube el balon a la pose de depositar (1,10 m) y lo suelta en el embudo.
  5. Se retira y le pide el pase a la canasta (/canasta/pase). El nodo lanzador.py gira la
     torreta hacia el jugador y saca el balon.

Para ubicarse usa el TF map -> base_footprint (AMCL de Nav2 sobre el mapa de la cancha). Si no
hay mapa usa la odometria, que se corre unos centimetros por metro y puede dejar el balon fuera
del embudo. Donde estan el balon y el jugador se le pasa por parametros (en coordenadas de la
cancha): la deteccion con LiDAR y camara es el siguiente paso.

Uso (el robot aparece en x:=-2.0 y:=0.0, que es el origen del mapa):
  ros2 launch hoopbot_description nav2.launch.py
  ros2 run hoopbot_description lanzador.py --ros-args -p use_sim_time:=true
  ros2 run hoopbot_description ciclo_demo.py --ros-args -p use_sim_time:=true
"""
import math
import threading
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# Poses del brazo [J1, J2, J3, J4] en rad (tabla 7.3; "recoger" con el balon a 0,62 m)
TRANSPORTAR = [0.0, -1.171, 2.492, 0.337]
RECOGER = [0.0, 0.771, 1.824, 0.546]
DEPOSITAR = [0.0, -0.115, 0.737, 0.949]
GARRA_ABIERTA, GARRA_CERRADA = 0.26, 0.0

# Donde queda el balon respecto al robot al recogerlo y al depositarlo (m, marco base_footprint)
BALON_AL_RECOGER = (0.62, 0.13)
BALON_AL_DEPOSITAR = (0.56, 0.13)


def angulo(a):
    return math.atan2(math.sin(a), math.cos(a))


class Ciclo(Node):
    def __init__(self):
        super().__init__('ciclo_demo')
        p = self.declare_parameter
        # Donde aparecio el robot (origen de odom en la cancha). Se asume yaw = 0.
        self.ox, self.oy = p('robot_x', -2.0).value, p('robot_y', 0.0).value
        self.balon = (p('balon_x', 1.5).value, p('balon_y', 0.0).value)
        self.canasta = (p('canasta_x', 11.3).value, p('canasta_y', 0.0).value)
        self.jugador = (p('jugador_x', 7.0).value, p('jugador_y', -3.0).value)
        # Lado por donde llega a la canasta (grados, en la cancha), lejos del corredor de pase
        self.lado = math.radians(p('lado_llegada', 135.0).value)
        self.distancia = p('distancia_canasta', 0.80).value
        self.vmax = p('velocidad', 0.8).value
        self.marco = p('marco', 'map').value  # 'map' (AMCL o SLAM) u 'odom'

        self.pub_cmd = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.pub_brazo = self.create_publisher(JointTrajectory, '/brazo_controller/joint_trajectory', 10)
        self.pub_garra = self.create_publisher(Float64MultiArray, '/garra_controller/commands', 10)
        self.pub_pase = self.create_publisher(Point, '/canasta/pase', 10)
        self.create_subscription(Odometry, '/diff_drive_controller/odom', self.odom, 10)
        self.create_subscription(LaserScan, '/scan_360', self.guardar_scan, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.guardar_scan2d, qos_profile_sensor_data)
        self.scan = None
        self.scan2d = None
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_timer(0.02, self.leer_tf)
        self.pose_odom = None
        self.pose_mapa = None
        self.fijo = None  # correccion mapa-odom congelada para las maniobras finas

    # ---------------------------------------------------------------- utilidades
    def guardar_scan(self, msg):
        self.scan = msg

    def guardar_scan2d(self, msg):
        self.scan2d = msg

    def puntos(self, scan, sensor, invertido, esperado, radio_busqueda):
        """Puntos de un LaserScan (en la cancha, segun donde el robot cree estar) cerca de 'esperado'."""
        x0, y0, th = self.pose
        c, s = math.cos(th), math.sin(th)
        pts = []
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r):
                continue
            a = scan.angle_min + i * scan.angle_increment
            lx, ly = r * math.cos(a), r * math.sin(a)
            if invertido:  # el LiDAR 2D va colgado al reves (roll de 180 grados)
                ly = -ly
            bx, by = sensor[0] + lx, sensor[1] + ly  # en base_footprint
            px, py = x0 + c * bx - s * by, y0 + s * bx + c * by
            if math.hypot(px - esperado[0], py - esperado[1]) < radio_busqueda:
                pts.append((px, py))
        return pts

    def medir_balon(self, esperado):
        """Ubica el balon con el LiDAR 2D (a 41 mm del piso el balon se ve como un circulo de
        radio 0,091 m). Junta 10 barridos para bajar el ruido de 3 cm."""
        pts = []
        for _ in range(10):
            if self.scan2d is not None:
                pts += self.puntos(self.scan2d, (0.326, 0.0), True, esperado, 0.35)
            self.esperar(0.1)
        c = ajustar_circulo(pts, 0.091)
        if c is None or math.hypot(c[0] - esperado[0], c[1] - esperado[1]) > 0.4:
            return None
        self.get_logger().info(f'Balon visto con el LiDAR 2D en ({c[0]:.2f}, {c[1]:.2f}), {len(pts)} puntos')
        return c

    def medir_canasta(self, esperado, radio_busqueda=0.9):
        """Ubica el eje de la canasta con el Mid-360 aplanado: el embudo se ve como un arco de
        radio 0,48 m (el aro mide 0,50, pero los haces pegan un poco mas abajo, en el cono). En
        el robot real esto lo hacen los AprilTag de la canasta (8.3). El eje queda en el mismo
        marco en que el robot cree estar, asi el error de ubicacion se cancela al acercarse."""
        if self.scan is None:
            return None
        pts = self.puntos(self.scan, (0.0, 0.0), False, esperado, radio_busqueda)  # /scan_360 ya esta en base_footprint
        c = ajustar_circulo(pts, 0.48)
        if c is None or math.hypot(c[0] - esperado[0], c[1] - esperado[1]) > 0.5:
            return None
        self.get_logger().info(f'Canasta vista con el Mid-360: eje en ({c[0]:.2f}, {c[1]:.2f}), {len(pts)} puntos')
        return c

    @staticmethod
    def yaw(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def odom(self, msg):
        # pasa de odom a la cancha
        p = msg.pose.pose
        self.pose_odom = (p.position.x + self.ox, p.position.y + self.oy, self.yaw(p.orientation))

    def leer_tf(self):
        if self.marco == 'odom':
            return
        try:
            t = self.tf.lookup_transform(self.marco, 'base_footprint', Time()).transform
        except Exception:
            return
        self.pose_mapa = (t.translation.x + self.ox, t.translation.y + self.oy, self.yaw(t.rotation))

    @property
    def pose(self):
        """Pose del robot en la cancha (x, y, yaw)."""
        if self.fijo is not None:
            # odometria (suave) llevada al mapa con la correccion del momento en que se congelo
            dx, dy, dth = self.fijo
            x, y, th = self.pose_odom
            c, s = math.cos(dth), math.sin(dth)
            return (c * x - s * y + dx, s * x + c * y + dy, th + dth)
        return self.pose_mapa if self.pose_mapa is not None else self.pose_odom

    def congelar(self):
        """Para acercarse al balon o a la canasta: AMCL salta unos cm de vez en cuando, y ahi se
        necesita precision de 1 a 2 cm. Se toma la correccion del mapa una vez y se sigue con la
        odometria, que en un tramo corto casi no se corre."""
        if self.pose_mapa is None:
            return
        xm, ym, thm = self.pose_mapa
        xo, yo, tho = self.pose_odom
        dth = angulo(thm - tho)
        c, s = math.cos(dth), math.sin(dth)
        self.fijo = (xm - (c * xo - s * yo), ym - (s * xo + c * yo), dth)

    def soltar(self):
        self.fijo = None

    def esperar(self, seg):
        """Espera en tiempo de simulacion."""
        t0 = self.get_clock().now()
        while (self.get_clock().now() - t0).nanoseconds < seg * 1e9:
            time.sleep(0.01)

    def vel(self, v, w):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.pub_cmd.publish(m)

    def brazo(self, q, seg):
        t = JointTrajectory()
        t.joint_names = ['j1', 'j2', 'j3', 'j4']
        t.points = [JointTrajectoryPoint(positions=[float(x) for x in q],
                                         time_from_start=Duration(sec=int(seg)))]
        self.pub_brazo.publish(t)
        self.esperar(seg + 1.0)

    def garra(self, a):
        self.pub_garra.publish(Float64MultiArray(data=[a, a, a]))
        self.esperar(2.0)

    def girar_hacia(self, punto, rumbo_relativo=0.0, tol=0.02):
        """Gira en su sitio hasta ver 'punto' con el angulo 'rumbo_relativo' (marco del robot)."""
        while rclpy.ok():
            x, y, th = self.pose
            e = angulo(math.atan2(punto[1] - y, punto[0] - x) - th - rumbo_relativo)
            if abs(e) < tol:
                break
            self.vel(0.0, max(-1.5, min(1.5, 2.5 * e)))
            self.esperar(0.05)
        self.vel(0.0, 0.0)
        self.esperar(0.5)

    def ir_a(self, punto, tol=0.08):
        """Va a un punto: primero gira y luego avanza corrigiendo el rumbo."""
        self.girar_hacia(punto, tol=0.05)
        while rclpy.ok():
            x, y, th = self.pose
            d = math.hypot(punto[0] - x, punto[1] - y)
            if d < tol:
                break
            e = angulo(math.atan2(punto[1] - y, punto[0] - x) - th)
            v = min(self.vmax, 0.8 * d) * max(0.0, math.cos(e))
            self.vel(max(v, 0.1), max(-1.5, min(1.5, 2.0 * e)))
            self.esperar(0.05)
        self.vel(0.0, 0.0)
        self.esperar(0.5)

    def acercarse(self, punto, rel, tol=0.01, congelar=True):
        """Avanza despacio hasta tener 'punto' en la posicion 'rel' del marco del robot."""
        rumbo = math.atan2(rel[1], rel[0])
        dist = math.hypot(*rel)
        if congelar:
            self.esperar(1.0)  # que AMCL se asiente con el robot quieto
            self.congelar()
        self.girar_hacia(punto, rumbo, tol=0.01)
        while rclpy.ok():
            x, y, th = self.pose
            d = math.hypot(punto[0] - x, punto[1] - y)
            if d - dist < tol:
                break
            e = angulo(math.atan2(punto[1] - y, punto[0] - x) - th - rumbo)
            self.vel(min(0.3, 1.0 * (d - dist)) + 0.03, 3.0 * e)
            self.esperar(0.02)
        self.vel(0.0, 0.0)
        self.esperar(0.5)

    def retroceder(self, metros):
        x0, y0, _ = self.pose
        while rclpy.ok() and math.hypot(self.pose[0] - x0, self.pose[1] - y0) < metros:
            self.vel(-0.3, 0.0)  # reversa maxima 0,3 m/s (seccion 12.1 / 2)
            self.esperar(0.05)
        self.vel(0.0, 0.0)
        self.esperar(0.5)

    # ---------------------------------------------------------------- el ciclo
    def correr(self):
        log = self.get_logger().info
        t0 = time.time()
        while self.pose_mapa is None and time.time() - t0 < 10.0 and self.marco != 'odom':
            time.sleep(0.1)
        while self.pose is None:
            time.sleep(0.1)
        log('Me ubico con ' + ('el mapa (' + self.marco + ')' if self.pose_mapa else 'la odometria'))
        bx, by = self.balon
        cx, cy = self.canasta

        log('1. Voy por el balon')
        self.garra(GARRA_CERRADA)
        self.brazo(TRANSPORTAR, 2)
        th = math.atan2(by - self.pose[1], bx - self.pose[0])
        self.ir_a((bx - 1.0 * math.cos(th), by - 1.0 * math.sin(th)))
        self.girar_hacia(self.balon)
        self.esperar(1.0)
        self.congelar()
        balon = self.medir_balon(self.balon) or self.balon
        self.acercarse(balon, BALON_AL_RECOGER, congelar=False)
        self.soltar()

        log('2. Recojo el balon')
        self.garra(GARRA_ABIERTA)
        self.brazo(RECOGER, 3)
        self.garra(GARRA_CERRADA)
        self.esperar(1.0)
        self.brazo(TRANSPORTAR, 4)

        log('3. Lo llevo a la canasta, por fuera del corredor de pase')
        ux, uy = math.cos(self.lado), math.sin(self.lado)
        self.ir_a((cx + 2.0 * ux, cy + 2.0 * uy), tol=0.15)
        self.girar_hacia((cx, cy))
        self.esperar(1.0)
        self.congelar()
        eje = self.medir_canasta((cx, cy)) or (cx, cy)
        # Con el brazo en transporte el balon va a 0,36 m delante del centro y a 0,62 m de alto,
        # y al subirlo pasa por 0,56 m: si se arrima de una vez, el balon pega contra el embudo.
        # Primero se para a 1,30 m, sube el balon por encima del aro (0,90 m) y despues avanza
        # hasta 0,80 m.
        self.acercarse(eje, (1.30, 0.0), tol=0.01, congelar=False)
        # mas cerca se ve mejor: vuelve a medir el eje (el balon queda a mas de 0,65 m del eje)
        self.esperar(1.0)
        eje = self.medir_canasta(eje, 0.65) or eje

        log('4. Deposito el balon en el embudo')
        self.brazo(DEPOSITAR, 4)
        self.acercarse(eje, (self.distancia, 0.0), tol=0.01, congelar=False)
        self.girar_hacia(eje, math.atan2(BALON_AL_DEPOSITAR[1], BALON_AL_DEPOSITAR[0]), tol=0.01)
        self.soltar()
        self.garra(GARRA_ABIERTA)
        # con la garra abierta, inclina la muneca hacia abajo para que el balon salga hacia el embudo
        self.brazo(DEPOSITAR[:3] + [1.57], 2)
        self.esperar(4.0)  # el balon rueda fuera de la garra y baja por el embudo
        self.retroceder(0.8)  # se retira con el brazo arriba, para no rozar el embudo
        self.brazo(TRANSPORTAR, 3)
        self.garra(GARRA_CERRADA)

        log('5. Le pido el pase a la canasta')
        self.esperar(2.0)
        self.pub_pase.publish(Point(x=self.jugador[0], y=self.jugador[1]))
        self.esperar(6.0)
        log('Listo')


def ajustar_circulo(pts, radio, vueltas=30):
    """Centro del circulo de radio conocido que mejor pasa por los puntos (Gauss-Newton con la
    distancia geometrica). Arranca en el centroide, que queda del lado concavo del arco visible."""
    if len(pts) < 5:
        return None
    pts = np.array(pts)
    centro = pts.mean(axis=0)
    for _ in range(vueltas):
        d = np.hypot(pts[:, 0] - centro[0], pts[:, 1] - centro[1])
        d[d < 1e-6] = 1e-6
        jac = np.c_[-(pts[:, 0] - centro[0]) / d, -(pts[:, 1] - centro[1]) / d]
        paso = np.linalg.lstsq(jac, -(d - radio), rcond=None)[0]
        centro = centro + paso
        if np.hypot(*paso) < 1e-4:
            break
    return (float(centro[0]), float(centro[1]))


def main():
    rclpy.init()
    nodo = Ciclo()
    ex = MultiThreadedExecutor()
    ex.add_node(nodo)
    threading.Thread(target=ex.spin, daemon=True).start()
    nodo.correr()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
