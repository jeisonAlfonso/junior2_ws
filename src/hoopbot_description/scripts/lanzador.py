#!/usr/bin/env python3
"""Lanzador de la canasta (secciones 8.2, 11.4 y 15.6 de la especificacion).

Escucha la orden de pase en /canasta/pase (geometry_msgs/Point: x, y del jugador en la cancha)
y hace el ciclo de la canasta:
  1. Gira la torreta hacia el jugador y prende los volantes con la consigna de la tabla 8.2.
  2. Cuando la torreta llega y la barrera S1 ve un balon en la camara, lo saca por la boca.
     Como dice la 15.6, no se simula el contacto con los volantes: se le da al balon la
     velocidad de salida con un empujon de un paso de simulacion.
  3. Apaga los volantes y publica el estado en /canasta/estado.

Uso:  ros2 run hoopbot_description lanzador.py
      ros2 topic pub --once /canasta/pase geometry_msgs/msg/Point "{x: 7.0, y: -3.0}"
"""
import math

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity, EntityWrench, LogicalCameraImage
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String

# Tabla 8.2: velocidad de salida (m/s) -> consigna de los volantes (rpm)
TABLA_8_2 = [(2.0, 472), (3.0, 707), (4.0, 943), (5.0, 1179), (6.0, 1415)]


def rpm_para(v):
    """Interpola la consigna de los volantes para una velocidad de salida."""
    v = min(max(v, TABLA_8_2[0][0]), TABLA_8_2[-1][0])
    for (v0, r0), (v1, r1) in zip(TABLA_8_2, TABLA_8_2[1:]):
        if v <= v1:
            return r0 + (r1 - r0) * (v - v0) / (v1 - v0)
    return TABLA_8_2[-1][1]


def angulo(a):
    return math.atan2(math.sin(a), math.cos(a))


class Lanzador(Node):
    def __init__(self):
        super().__init__('lanzador')
        # Donde esta la canasta en la cancha (lo mismo que usa gazebo.launch.py)
        self.cx = self.declare_parameter('canasta_x', 11.3).value
        self.cy = self.declare_parameter('canasta_y', 0.0).value
        self.cyaw = self.declare_parameter('canasta_yaw', math.pi).value
        self.masa = self.declare_parameter('masa_balon', 0.60).value
        self.paso = self.declare_parameter('paso_sim', 0.001).value  # max_step_size del mundo
        self.dist_min = self.declare_parameter('distancia_minima', 2.0).value  # seccion 2

        self.pub_torreta = self.create_publisher(Float64, '/canasta/torreta/cmd_pos', 10)
        self.pub_izq = self.create_publisher(Float64, '/canasta/volante_izq/cmd_vel', 10)
        self.pub_der = self.create_publisher(Float64, '/canasta/volante_der/cmd_vel', 10)
        self.pub_empujon = self.create_publisher(EntityWrench, '/mundo/empujon', 10)
        self.pub_estado = self.create_publisher(String, '/canasta/estado', 10)
        self.create_subscription(Point, '/canasta/pase', self.orden, 10)
        self.create_subscription(JointState, '/canasta/joint_states', self.juntas, 10)
        self.create_subscription(LogicalCameraImage, '/canasta/barrera_s1', self.barrera, 10)

        self.torreta = 0.0      # angulo actual de la torreta
        self.balon = None       # nombre del balon que ve S1
        self.pedido = None      # (angulo objetivo, velocidad de salida)
        self.t_volantes = None  # cuando se prendieron los volantes
        self.t_lanzado = None
        self.create_timer(0.05, self.ciclo)
        self.estado('listo')

    def estado(self, texto):
        self.pub_estado.publish(String(data=texto))
        self.get_logger().info(texto)

    def juntas(self, msg):
        if 'torreta_joint' in msg.name:
            self.torreta = msg.position[msg.name.index('torreta_joint')]

    def barrera(self, msg):
        balones = [m.name for m in msg.model if m.name.startswith('balon')]
        self.balon = balones[0] if balones else None

    def orden(self, jugador):
        dx, dy = jugador.x - self.cx, jugador.y - self.cy
        d = math.hypot(dx, dy)
        if d < self.dist_min:
            self.estado(f'no lanzo: el jugador esta a {d:.1f} m (minimo {self.dist_min} m)')
            return
        if self.balon is None:
            self.estado('no lanzo: no hay balon en la camara (S1 libre)')
            return
        # Velocidad de salida: 2 m/s a 2 m y sube hasta 6 m/s a 12 m (tabla 8.2)
        v = min(6.0, 2.0 + 0.4 * (d - 2.0))
        # Angulo de la torreta: el mas cercano al actual (el giro es continuo)
        objetivo = self.torreta + angulo(math.atan2(dy, dx) - self.cyaw - self.torreta)
        self.pedido = (objetivo, v)
        self.pub_torreta.publish(Float64(data=objetivo))
        w = rpm_para(v) * 2 * math.pi / 60  # rad/s (se limita a 150 rad/s, seccion 15.6)
        w = min(w, 150.0)
        self.pub_izq.publish(Float64(data=w))     # los dos giran hacia afuera
        self.pub_der.publish(Float64(data=-w))
        self.t_volantes = self.get_clock().now()
        self.estado(f'pase a {d:.1f} m: torreta a {math.degrees(objetivo):.0f} grados, '
                    f'{v:.1f} m/s, volantes a {rpm_para(v):.0f} rpm')

    def ciclo(self):
        ahora = self.get_clock().now()
        if self.t_lanzado is not None:
            if (ahora - self.t_lanzado).nanoseconds > 1.0e9:  # apaga los volantes
                self.pub_izq.publish(Float64(data=0.0))
                self.pub_der.publish(Float64(data=0.0))
                self.t_lanzado = None
                self.estado('listo')
            return
        if self.pedido is None:
            return
        objetivo, v = self.pedido
        listo_torreta = abs(angulo(objetivo - self.torreta)) < 0.03
        listo_volantes = (ahora - self.t_volantes).nanoseconds > 0.3e9  # 0,1 a 0,3 s
        if not (listo_torreta and listo_volantes):
            return
        if self.balon is None:
            self.estado('no lanzo: el balon ya no esta en la camara')
            self.pedido = None
            return
        # Empujon de un paso: impulso = m * v en la direccion de la boca de salida
        rumbo = self.cyaw + self.torreta
        f = self.masa * v / self.paso
        e = EntityWrench()
        e.header.stamp = ahora.to_msg()
        e.entity = Entity(name=self.balon, type=Entity.MODEL)
        e.wrench.force.x = f * math.cos(rumbo)
        e.wrench.force.y = f * math.sin(rumbo)
        self.pub_empujon.publish(e)
        self.estado(f'lanzado {self.balon} a {v:.1f} m/s')
        self.pedido = None
        self.t_lanzado = ahora


def main():
    rclpy.init()
    rclpy.spin(Lanzador())


if __name__ == '__main__':
    main()
