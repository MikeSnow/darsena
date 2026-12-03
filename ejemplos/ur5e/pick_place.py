"""Pick and place con el UR5e, la pinza Robotiq y MoveIt 2 en Dársena (hito 13).

Con `ros2 launch ejemplos/ur5e/moveit.launch.py` en marcha y Dársena en el escenario ur5e-pick-place:
  python3 ejemplos/ur5e/pick_place.py [--piezas 10]

Coge las diez piezas de la mesa y las deja en la caja. Cada objetivo pasa por la IK de MoveIt (/compute_ik)
sembrada con el estado actual (soluciones cercanas: sin vueltas de muñeca); los tránsitos van en PTP de Pilz
(interpolación articular), bajar y subir en LIN (línea recta), y la pinza con la acción GripperCommand (la del
driver de Robotiq). Si una pieza falla, se reintenta (hasta 3 veces). Las piezas se
leen del escenario (escenarios/ur5e-pick-place.json): es la «percepción». Al final lee /darsena/zona/caja (cuántas
hay en la caja, que cuenta Dársena) y sale con 0 si están todas.
"""
import argparse
import json
import os
import sys
import time

import rclpy
from control_msgs.action import GripperCommand
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import AttachedCollisionObject, BoundingVolume, CollisionObject, Constraints, JointConstraint, MotionPlanRequest, OrientationConstraint, PlanningScene, PlanningSceneComponents, PositionConstraint
from moveit_msgs.srv import GetPlanningScene, GetPositionIK
from sensor_msgs.msg import JointState
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import UInt16

AQUI = os.path.dirname(os.path.abspath(__file__))
ESCENARIO = os.path.join(AQUI, '..', '..', 'escenarios', 'ur5e-pick-place.json')
# El escenario coloca el UR5e con su marco «base» (el de la DH y del controlador de UR) en (−0,45; 0; 0,75), sin
# giro. El base_link de ROS es el mismo punto girado 180° en z (convención de ur_description).
BASE = (-0.45, 0.0, 0.75)
# los dedos de la 2F-85 cierran a 0,123 m de tool0 (los del URDF de robotiq_description son algo más largos):
# se agarra 1 cm más arriba, por la mitad superior de la pieza; la herramienta mira hacia abajo (180° en x)
TCP = 0.135
# eslabones de la pinza (robotiq_description): pueden tocar la pieza adjunta
PINZA = ['robotiq_85_base_link', 'robotiq_85_left_knuckle_link', 'robotiq_85_right_knuckle_link', 'robotiq_85_left_finger_link', 'robotiq_85_right_finger_link',
         'robotiq_85_left_inner_knuckle_link', 'robotiq_85_right_inner_knuckle_link', 'robotiq_85_left_finger_tip_link', 'robotiq_85_right_finger_tip_link']
ABAJO = (1.0, 0.0, 0.0, 0.0)
CERRADA, ABIERTA = 0.8, 0.0


def en_base(p):
    """Del mundo de Dársena a base_link: traslación y giro de 180° en z."""
    return (-(p[0] - BASE[0]), -(p[1] - BASE[1]), p[2] - BASE[2])


class PickPlace(Node):
    def __init__(self):
        super().__init__('ur5e_pick_place', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.mover = ActionClient(self, MoveGroup, '/move_action')
        self.pinza = ActionClient(self, GripperCommand, '/robotiq_gripper_controller/gripper_cmd')
        self.escena = self.create_publisher(PlanningScene, '/planning_scene', 10)
        self.en_caja = 0
        self.create_subscription(UInt16, '/darsena/zona/caja', lambda m: setattr(self, 'en_caja', m.data), 10)
        self.ik = self.create_client(GetPositionIK, '/compute_ik')
        self.consulta_escena = self.create_client(GetPlanningScene, '/get_planning_scene')
        self.estado = None
        self.create_subscription(JointState, '/joint_states', lambda m: setattr(self, 'estado', m), 10)

    def resolver_ik(self, xyz):
        """Articulaciones para tool0 en xyz (mirando abajo), cerca del estado actual; None si no hay."""
        req = GetPositionIK.Request()
        req.ik_request.group_name = 'ur_manipulator'
        req.ik_request.avoid_collisions = True
        req.ik_request.robot_state.joint_state = self.estado
        req.ik_request.pose_stamped.header.frame_id = 'base_link'
        p = req.ik_request.pose_stamped.pose
        p.position.x, p.position.y, p.position.z = xyz
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = ABAJO
        req.ik_request.timeout.sec = 1
        f = self.ik.call_async(req)
        rclpy.spin_until_future_complete(self, f)
        r = f.result()
        if r.error_code.val != 1:
            return None
        js = r.solution.joint_state
        return {n: q for n, q in zip(js.name, js.position) if not n.startswith('robotiq')}

    def ir_articular(self, q):
        """PTP de Pilz a unas articulaciones."""
        req = MotionPlanRequest()
        req.group_name = 'ur_manipulator'
        req.pipeline_id = 'pilz_industrial_motion_planner'
        req.planner_id = 'PTP'
        req.max_velocity_scaling_factor = 0.5
        req.max_acceleration_scaling_factor = 0.5
        c = Constraints()
        c.joint_constraints = [JointConstraint(joint_name=n, position=v, tolerance_above=0.001, tolerance_below=0.001, weight=1.0) for n, v in q.items()]
        req.goal_constraints = [c]
        return self.ejecutar(req)

    def ejecutar(self, req):
        meta = MoveGroup.Goal()
        meta.request = req
        meta.planning_options.plan_only = False
        f = self.mover.send_goal_async(meta)
        rclpy.spin_until_future_complete(self, f)
        r = f.result().get_result_async()
        rclpy.spin_until_future_complete(self, r)
        return r.result().result.error_code.val == 1

    def ir_ptp(self, xyz):
        q = self.resolver_ik(xyz)
        if q is None:
            self.get_logger().warn(f'sin IK para {[round(v, 3) for v in xyz]} desde {[round(v, 2) for v in self.estado.position]}')
            return False
        if not self.ir_articular(q):
            self.get_logger().warn(f'PTP a {[round(v, 2) for v in q.values()]}: no se ejecuta')
            return False
        return True

    def caja_colision(self, nombre, centro, tam):
        o = CollisionObject()
        o.header.frame_id = 'base_link'
        o.id = nombre
        p = Pose()
        p.position.x, p.position.y, p.position.z = en_base(centro)
        p.orientation.w = 1.0
        o.primitives, o.primitive_poses, o.operation = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[2 * t for t in tam])], [p], CollisionObject.ADD
        return o

    def adjuntar(self, nombre, centro, tam):
        """La pieza cogida, adjunta a la pinza en la escena de planificación: MoveIt la lleva con el brazo y evita que
        choque (con la mesa, la caja o el propio brazo); los eslabones de la pinza pueden tocarla."""
        a = AttachedCollisionObject()
        a.link_name = 'tool0'
        a.object = self.caja_colision(nombre, centro, tam)
        a.touch_links = PINZA
        ps = PlanningScene(is_diff=True)
        ps.robot_state.is_diff = True
        ps.robot_state.attached_collision_objects = [a]
        self.escena.publish(ps)

    def soltar_adjunto(self, nombre):
        a = AttachedCollisionObject()
        a.link_name = 'tool0'
        a.object.id = nombre
        a.object.operation = CollisionObject.REMOVE
        quitar = CollisionObject()
        quitar.id = nombre
        quitar.operation = CollisionObject.REMOVE
        ps = PlanningScene(is_diff=True)
        ps.robot_state.is_diff = True
        ps.robot_state.attached_collision_objects = [a]
        ps.world.collision_objects = [quitar]
        self.escena.publish(ps)

    def adjuntos(self):
        """Objetos adjuntos al robot en la escena de planificación de MoveIt (consultada)."""
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        for _ in range(20):
            f = self.consulta_escena.call_async(req)
            rclpy.spin_until_future_complete(self, f, timeout_sec=2)
            if f.result() is not None:
                return [x.object.id for x in f.result().scene.robot_state.attached_collision_objects]
        return None

    def poner_escena(self, e):
        # la mesa, 1 cm más baja en la escena de planificación: margen para las puntas de los dedos al agarrar
        objetos = [self.caja_colision('mesa', (0, 0, 0.72), (0.6, 0.4, 0.02))]
        # las paredes de la caja, 3 cm más bajas: margen para los dedos del URDF (más anchos que los de la pinza
        # simulada) al soltar; si no, un roce deja el brazo en un estado de partida en colisión y MoveIt no planifica
        for o in e['mundo']['objetos']:
            if o['nombre'].startswith('caja'):
                sx, sy, sz = o['tamano']
                bajar = 0.015 if o['nombre'] != 'caja_fondo' else 0.0
                objetos.append(self.caja_colision(o['nombre'], (o['pos'][0], o['pos'][1], o['pos'][2] - bajar), (sx, sy, sz - bajar)))
        ps = PlanningScene(is_diff=True)
        ps.world.collision_objects = objetos
        for _ in range(3):
            self.escena.publish(ps)
            time.sleep(0.3)

    def ir(self, xyz, pipeline='ompl', planner='', intentos=3):
        req = MotionPlanRequest()
        req.group_name = 'ur_manipulator'
        req.pipeline_id = pipeline
        req.planner_id = planner
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 0.4
        req.max_acceleration_scaling_factor = 0.4
        c = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = 'base_link'
        pc.link_name = 'tool0'
        bv = BoundingVolume()
        bv.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.002])]
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = xyz
        pose.orientation.w = 1.0
        bv.primitive_poses = [pose]
        pc.constraint_region = bv
        pc.weight = 1.0
        oc = OrientationConstraint()
        oc.header.frame_id = 'base_link'
        oc.link_name = 'tool0'
        oc.orientation.x, oc.orientation.y, oc.orientation.z, oc.orientation.w = ABAJO
        oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = 0.02
        oc.weight = 1.0
        c.position_constraints, c.orientation_constraints = [pc], [oc]
        req.goal_constraints = [c]
        meta = MoveGroup.Goal()
        meta.request = req
        meta.planning_options.plan_only = False
        for _ in range(intentos):
            f = self.mover.send_goal_async(meta)
            rclpy.spin_until_future_complete(self, f)
            r = f.result().get_result_async()
            rclpy.spin_until_future_complete(self, r)
            codigo = r.result().result.error_code.val
            if codigo == 1:
                return True
            self.get_logger().warn(f'{pipeline}/{planner or "-"} a {[round(v, 3) for v in xyz]}: código {codigo}, otra vez')
        return False

    def pinza_a(self, posicion):
        meta = GripperCommand.Goal()
        meta.command.position = posicion
        meta.command.max_effort = 60.0
        f = self.pinza.send_goal_async(meta)
        rclpy.spin_until_future_complete(self, f)
        r = f.result().get_result_async()
        rclpy.spin_until_future_complete(self, r)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--piezas', type=int, default=10)
    a = ap.parse_args()
    e = json.load(open(ESCENARIO, encoding='utf-8'))
    piezas = [o for o in e['mundo']['objetos'] if o['nombre'].startswith('pieza')][: a.piezas]
    zona = e['zonas'][0]
    caja = ((zona['min'][0] + zona['max'][0]) / 2, (zona['min'][1] + zona['max'][1]) / 2, 0.75)
    rclpy.init()
    n = PickPlace()
    if not n.mover.wait_for_server(timeout_sec=90) or not n.pinza.wait_for_server(timeout_sec=60) or not n.ik.wait_for_service(timeout_sec=30):
        print('✗ no aparecen /move_action o la acción de la pinza')
        sys.exit(1)
    while n.estado is None:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.poner_escena(e)
    t0 = time.monotonic()
    ok = True
    adjuntos_vistos = []
    for i, p in enumerate(piezas):
        x, y, z = en_base(p['pos'])
        # cada pieza en su hueco de una rejilla de 5 × 2 dentro de la caja (si se
        # sueltan todas en el centro desde arriba, rebotan, se apilan y alguna sale por encima de la pared); las
        # puntas de los dedos quedan justo por encima de la pared (soltada a unos 7 cm del fondo)
        hx = caja[0] + (-0.1 + 0.05 * (i % 5))
        hy = caja[1] + (-0.04 if i < 5 else 0.04)
        pasos = [
            ('abrir', lambda: n.pinza_a(ABIERTA)),
            ('encima', lambda: n.ir_ptp((x, y, z + TCP + 0.12))),
            ('bajar', lambda: n.ir((x, y, z + TCP), 'pilz_industrial_motion_planner', 'LIN', 1)),
            ('cerrar', lambda: n.pinza_a(CERRADA)),
            ('adjuntar', lambda: n.adjuntar(p['nombre'], p['pos'], p['tamano'])),
            ('comprobar el adjunto', lambda: adjuntos_vistos.append(n.adjuntos())),
            ('subir', lambda: n.ir((x, y, z + TCP + 0.12), 'pilz_industrial_motion_planner', 'LIN', 1)),
            ('a la caja', lambda: n.ir_ptp(en_base((hx, hy, caja[2] + TCP + 0.16)))),
            ('bajar a su hueco', lambda: n.ir(en_base((hx, hy, caja[2] + TCP + 0.09)), 'pilz_industrial_motion_planner', 'LIN', 1)),
            ('soltar', lambda: n.pinza_a(ABIERTA)),
            ('quitar el adjunto', lambda: n.soltar_adjunto(p['nombre'])),
            ('salir de la caja', lambda: n.ir(en_base((hx, hy, caja[2] + TCP + 0.16)), 'pilz_industrial_motion_planner', 'LIN', 1)),
        ]
        for intento in range(3):
            fallo = next((nombre for nombre, paso in pasos if paso() is False), None)
            if fallo is None:
                break
            print(f'  pieza {i + 1}: falla «{fallo}» (intento {intento + 1}); otra vez desde arriba', flush=True)
            n.pinza_a(ABIERTA)
            n.soltar_adjunto(p['nombre'])
            n.ir_ptp((x, y, z + TCP + 0.2))
        else:
            ok = False
        rclpy.spin_once(n, timeout_sec=0.6)
        print(f'· pieza {i + 1}/{len(piezas)}: {n.en_caja} en la caja ({time.monotonic() - t0:.0f} s)', flush=True)
    t = time.monotonic()
    while time.monotonic() - t < 2:
        rclpy.spin_once(n, timeout_sec=0.1)
    # la pieza cogida estaba adjunta a la pinza en la escena de MoveIt mientras se movía con ella, y al final no queda ninguna
    con_adjunto = sum(1 for i, a_ in enumerate(adjuntos_vistos) if a_ is not None and len(a_) == 1)
    al_final = n.adjuntos()
    print(f'· escena de planificación: la pieza adjunta a la pinza en {con_adjunto} de {len(adjuntos_vistos)} agarres; al final, {len(al_final) if al_final is not None else "?"} adjuntas', flush=True)
    ok = ok and n.en_caja >= len(piezas) and con_adjunto == len(adjuntos_vistos) and al_final == []
    print(f"{'✓' if ok else '✗'} pick and place: {n.en_caja} de {len(piezas)} piezas en la caja en {time.monotonic() - t0:.0f} s", flush=True)
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
