#!/usr/bin/env python3
"""
palletizing_node.py - version PARAMETRIZABLE con objetivos ARTICULARES.

Genera un patron de N = filas x columnas x capas cajas y, para cada una,
ejecuta el ciclo PICK -> PLACE. Las poses de PLACE se reparten en rejilla
en el espacio ARTICULAR (no cartesiano), partiendo de una pose base que
sabemos alcanzable, de modo que:

  - el numero de cajas es parametrizable desde palletizing.yaml,
  - cada caja produce un movimiento visiblemente distinto,
  - se mantiene la robustez de los objetivos articulares (sin IK, sin
    problemas de frame, sin colisiones invisibles) y plan_only=True.

Mapeo rejilla -> articulaciones:
  columna -> giro de la base   (ur30_shoulder_pan_joint)
  fila    -> codo              (ur30_elbow_joint)
  capa    -> elevacion hombro  (ur30_shoulder_lift_joint)
"""
import os
import yaml
from typing import List

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (Constraints, JointConstraint,
                             MotionPlanRequest, PlanningOptions)


# Nombres de las articulaciones del UR30 con prefijo "ur30_"
JOINT_NAMES = [
    "ur30_shoulder_pan_joint",
    "ur30_shoulder_lift_joint",
    "ur30_elbow_joint",
    "ur30_wrist_1_joint",
    "ur30_wrist_2_joint",
    "ur30_wrist_3_joint",
]

# Poses fijas (radianes) -- zona probada como alcanzable
POSE_HOME = [0.0, -0.8, -0.8, -1.5, 1.5, 0.0]
POSE_PICK = [0.9, -0.5, -1.1, -1.5, 1.5, 0.0]

# Pose base de PLACE (centro del pallet) y pasos de la rejilla
BASE_PLACE = [-0.6, -0.6, -1.0, -1.5, 1.5, 0.0]
PAN_STEP = 0.45
ELBOW_STEP = 0.15   # codo por fila
LIFT_STEP = 0.12    # elevacion de hombro por capa

# Limites de seguridad para no salirse de la zona alcanzable
PAN_MIN, PAN_MAX = -1.10, 0.60
ELBOW_MIN, ELBOW_MAX = -1.30, -0.70
LIFT_MIN, LIFT_MAX = -0.90, -0.20


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def cargar_dimensiones() -> tuple:
    """Lee filas/columnas/capas de palletizing.yaml. Defaults 3x3x1."""
    filas, columnas, capas = 3, 3, 1
    try:
        cfg_path = os.path.join(
            get_package_share_directory('ur3_palletizing'),
            'config', 'palletizing.yaml')
        with open(cfg_path, 'r') as f:
            data = yaml.safe_load(f) or {}
        filas = int(data.get('filas', filas))
        columnas = int(data.get('columnas', columnas))
        capas = int(data.get('capas', capas))
    except Exception:
        pass
    return max(1, filas), max(1, columnas), max(1, capas)


def generar_poses_place(filas: int, columnas: int, capas: int) -> List[dict]:
    """Genera la lista de poses articulares de PLACE en rejilla."""
    poses = []
    idx = 0
    for k in range(capas):
        for f in range(filas):
            for c in range(columnas):
                pan = BASE_PLACE[0] + (c - (columnas - 1) / 2.0) * PAN_STEP
                lift = BASE_PLACE[1] + k * LIFT_STEP
                elbow = BASE_PLACE[2] + (f - (filas - 1) / 2.0) * ELBOW_STEP
                pose = [
                    _clamp(pan, PAN_MIN, PAN_MAX),
                    _clamp(lift, LIFT_MIN, LIFT_MAX),
                    _clamp(elbow, ELBOW_MIN, ELBOW_MAX),
                    BASE_PLACE[3], BASE_PLACE[4], BASE_PLACE[5],
                ]
                idx += 1
                poses.append({'idx': idx, 'fila': f, 'columna': c,
                              'capa': k, 'joints': pose})
    return poses


class PalletizingNode(Node):
    PLANNING_GROUP = "ur_arm"

    def __init__(self):
        super().__init__('palletizing_node')

        self.declare_parameter('planner_id', 'RRTConnectkConfigDefault')
        self.planner_id = self.get_parameter(
            'planner_id').get_parameter_value().string_value

        self.filas, self.columnas, self.capas = cargar_dimensiones()
        self.poses_place = generar_poses_place(
            self.filas, self.columnas, self.capas)
        self.n_cajas = len(self.poses_place)

        self.get_logger().info("Paletizado por objetivos articulares.")
        self.get_logger().info(
            f"Patron: {self.filas}x{self.columnas}x{self.capas} "
            f"= {self.n_cajas} cajas.")

        # Construye la secuencia de pasos: HOME, (PICK, PLACE)xN, HOME FINAL
        self.pasos = [(POSE_HOME, "HOME")]
        for p in self.poses_place:
            self.pasos.append((POSE_PICK, f"PICK caja {p['idx']}"))
            self.pasos.append((p['joints'], f"PLACE caja {p['idx']}"))
        self.pasos.append((POSE_HOME, "HOME FINAL"))

        self.paso_idx = 0
        self._goal_in_flight = False
        self._ultimo_ok = True
        self._nombre_paso = ""
        self._error = False
        self._iniciado = False

        self.ac = ActionClient(self, MoveGroup, '/move_action')
        self.get_logger().info("Esperando servidor MoveGroup...")
        if not self.ac.wait_for_server(timeout_sec=20.0):
            self.get_logger().error("MoveGroup no disponible.")
            raise RuntimeError("MoveGroup no disponible")
        self.get_logger().info("Conectado a MoveGroup.")

        self.timer = self.create_timer(8.0, self._tick)

    def _build_joint_goal(self, joint_values: List[float]) -> MoveGroup.Goal:
        req = MotionPlanRequest()
        req.group_name = self.PLANNING_GROUP
        req.num_planning_attempts = 2
        req.allowed_planning_time = 2.0
        req.planner_id = self.planner_id
        req.max_velocity_scaling_factor = 0.30
        req.max_acceleration_scaling_factor = 0.30

        c = Constraints()
        for name, value in zip(JOINT_NAMES, joint_values):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = value
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        req.goal_constraints = [c]

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options = PlanningOptions()
        goal.planning_options.plan_only = True
        return goal

    def _send_joints(self, joints: List[float], nombre: str):
        self.get_logger().info(
            f"  -> {nombre}: {[f'{v:.2f}' for v in joints]}")
        self._goal_in_flight = True
        self._nombre_paso = nombre
        send_future = self.ac.send_goal_async(self._build_joint_goal(joints))
        send_future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error(f"    {self._nombre_paso}: rechazado.")
            self._ultimo_ok = False
            self._goal_in_flight = False
            return
        handle.get_result_async().add_done_callback(self._on_goal_result)

    def _on_goal_result(self, future):
        res = future.result()
        ok = (res is not None and res.result.error_code.val == 1)
        if ok:
            self.get_logger().info(f"    {self._nombre_paso} OK")
        else:
            code = res.result.error_code.val if res is not None else "?"
            self.get_logger().warn(
                f"    {self._nombre_paso} FALLO (codigo={code})")
        self._ultimo_ok = ok
        self._goal_in_flight = False

    def _tick(self):
        if self._goal_in_flight:
            return

        if not self._ultimo_ok and not self._error:
            self._error = True
            self.get_logger().error("Estado ERROR. Aborto.")
            self.timer.cancel()
            rclpy.try_shutdown()
            return

        if not self._iniciado:
            self.get_logger().info("Inicio del paletizado.")
            self._iniciado = True

        if self.paso_idx < len(self.pasos):
            joints, nombre = self.pasos[self.paso_idx]
            self._send_joints(joints, nombre)
            self.paso_idx += 1
        else:
            self.get_logger().info(
                f"Paletizado COMPLETO: {self.n_cajas} cajas colocadas.")
            self.timer.cancel()
            rclpy.try_shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PalletizingNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        print(f"Error: {e}")
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
