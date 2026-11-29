#!/usr/bin/env python3
"""Ciclo completo del HoopBot (seccion 3.3 de la especificacion), para la demo en Gazebo.

  1. Va hasta el balon y se detiene con el balon a 0,62 m del eje de las ruedas.
  2. Baja la garra abierta, la cierra y sube el balon a la pose de transporte.
  3. Va a la canasta por fuera del corredor de pase y se para a 0,84 m de su eje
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

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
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
        self.distancia = p('distancia_canasta', 0.84).value
        self.vmax = p('velocidad', 0.8).value
        self.marco = p('marco', 'map').value  # 'map' (AMCL o SLAM) u 'odom'

        self.pub_cmd = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.pub_brazo = self.create_publisher(JointTrajectory, '/brazo_controller/joint_trajectory', 10)
        self.pub_garra = self.create_publisher(Float64MultiArray, '/garra_controller/commands', 10)
        self.pub_pase = self.create_publisher(Point, '/canasta/pase', 10)
        self.create_subscription(Odometry, '/diff_drive_controller/odom', self.odom, 10)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_timer(0.02, self.leer_tf)
        self.pose_odom = None
        self.pose_mapa = None

    # ---------------------------------------------------------------- utilidades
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
        return self.pose_mapa if self.pose_mapa is not None else self.pose_odom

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

    def acercarse(self, punto, rel, tol=0.01):
        """Avanza despacio hasta tener 'punto' en la posicion 'rel' del marco del robot."""
        rumbo = math.atan2(rel[1], rel[0])
        dist = math.hypot(*rel)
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
        self.acercarse(self.balon, BALON_AL_RECOGER)

        log('2. Recojo el balon')
        self.garra(GARRA_ABIERTA)
        self.brazo(RECOGER, 3)
        self.garra(GARRA_CERRADA)
        self.esperar(1.0)
        self.brazo(TRANSPORTAR, 4)

        log('3. Lo llevo a la canasta, por fuera del corredor de pase')
        ux, uy = math.cos(self.lado), math.sin(self.lado)
        self.ir_a((cx + 2.0 * ux, cy + 2.0 * uy), tol=0.15)
        eje = (cx, cy)
        self.acercarse(eje, (self.distancia, 0.0), tol=0.01)
        self.girar_hacia(eje, math.atan2(BALON_AL_DEPOSITAR[1], BALON_AL_DEPOSITAR[0]), tol=0.01)

        log('4. Deposito el balon en el embudo')
        self.brazo(DEPOSITAR, 4)
        self.garra(GARRA_ABIERTA)
        # con la garra abierta, inclina la muneca hacia abajo para que el balon salga hacia el embudo
        self.brazo(DEPOSITAR[:3] + [1.57], 2)
        self.esperar(4.0)  # el balon rueda fuera de la garra y baja por el embudo
        self.brazo(TRANSPORTAR, 3)
        self.garra(GARRA_CERRADA)
        self.retroceder(0.8)

        log('5. Le pido el pase a la canasta')
        self.esperar(2.0)
        self.pub_pase.publish(Point(x=self.jugador[0], y=self.jugador[1]))
        self.esperar(6.0)
        log('Listo')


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
