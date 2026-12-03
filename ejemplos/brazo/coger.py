"""Hito 3: MoveIt 2 coge el cubo de la mesa de Dársena y lo levanta.

Con Dársena en la escena «brazo» (navegador o `npm run headless -- --escena brazo`), el puente en marcha y
`ros2 launch ejemplos/brazo/moveit.launch.py`:

  python3 ejemplos/brazo/coger.py

Pide a move_group (acción /move_action, la misma que usa RViz) que planifique con OMPL y ejecute cada movimiento:
abrir, ir encima del cubo, bajar, cerrar y levantar. El cubo está en (0,45; 0; 0,02) respecto a la base del brazo;
la pinza baja vertical (giro de 180° alrededor de y). Antes añade la mesa a la escena de planificación.
"""
import sys
import time

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (BoundingVolume, CollisionObject, Constraints, JointConstraint, MotionPlanRequest,
                             MoveItErrorCodes, OrientationConstraint, PlanningScene, PositionConstraint)
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from shape_msgs.msg import SolidPrimitive

CUBO = (0.45, 0.0, 0.02)
ABAJO = (0.0, 1.0, 0.0, 0.0)  # cuaternión x, y, z, w: pinza apuntando hacia abajo


class Cliente(Node):
    def __init__(self):
        super().__init__('darsena_coger', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.accion = ActionClient(self, MoveGroup, '/move_action')
        self.escena = self.create_publisher(PlanningScene, '/planning_scene', 10)

    def mesa(self):
        """La mesa como obstáculo (la base del brazo está en su cara superior)."""
        o = CollisionObject()
        o.header.frame_id = 'base_link'
        o.id = 'mesa'
        caja = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[1.0, 0.9, 0.4])
        p = Pose()
        p.position.x, p.position.z = 0.3, -0.2 - 0.001
        p.orientation.w = 1.0
        o.primitives, o.primitive_poses, o.operation = [caja], [p], CollisionObject.ADD
        ps = PlanningScene(is_diff=True)
        ps.world.collision_objects = [o]
        self.escena.publish(ps)

    def objetivo_pose(self, x, y, z):
        c = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = 'base_link'
        pc.link_name = 'pinza_tcp'
        bv = BoundingVolume()
        bv.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.004])]
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.w = 1.0
        bv.primitive_poses = [pose]
        pc.constraint_region = bv
        pc.weight = 1.0
        oc = OrientationConstraint()
        oc.header.frame_id = 'base_link'
        oc.link_name = 'pinza_tcp'
        oc.orientation.x, oc.orientation.y, oc.orientation.z, oc.orientation.w = ABAJO
        oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = 0.05
        oc.absolute_z_axis_tolerance = 0.1  # el cubo es cuadrado: la pinza debe llegar alineada con sus caras
        oc.weight = 1.0
        c.position_constraints, c.orientation_constraints = [pc], [oc]
        return c

    def objetivo_pinza(self, apertura):
        c = Constraints()
        jc = JointConstraint(joint_name='dedo_izq', position=apertura, tolerance_above=0.002, tolerance_below=0.002, weight=1.0)
        c.joint_constraints = [jc]
        return c

    def mover(self, grupo, objetivo, nombre):
        goal = MoveGroup.Goal()
        r = MotionPlanRequest()
        r.group_name = grupo
        r.goal_constraints = [objetivo]
        r.num_planning_attempts = 5
        r.allowed_planning_time = 5.0
        r.max_velocity_scaling_factor = 0.5
        r.max_acceleration_scaling_factor = 0.5
        r.pipeline_id = 'ompl'
        goal.request = r
        goal.planning_options.plan_only = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        t0 = time.time()
        fut = self.accion.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut)
        res_fut = fut.result().get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        code = res_fut.result().result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            print(f'✗ {nombre}: código de error de MoveIt {code}', flush=True)
            sys.exit(1)
        print(f'✓ {nombre} ({time.time() - t0:.1f} s)', flush=True)


def main():
    rclpy.init()
    n = Cliente()
    if not n.accion.wait_for_server(timeout_sec=20):
        sys.exit('✗ no encuentro /move_action: ¿está lanzado moveit.launch.py?')
    n.mesa()
    time.sleep(1.0)
    n.mover('pinza', n.objetivo_pinza(0.04), 'abrir la pinza')
    n.mover('brazo', n.objetivo_pose(CUBO[0], CUBO[1], CUBO[2] + 0.12), 'encima del cubo')
    n.mover('brazo', n.objetivo_pose(CUBO[0], CUBO[1], CUBO[2] + 0.005), 'bajar')
    n.mover('pinza', n.objetivo_pinza(0.0), 'cerrar la pinza')
    n.mover('brazo', n.objetivo_pose(CUBO[0], CUBO[1], CUBO[2] + 0.15), 'levantar')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
