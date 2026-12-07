#KUKA KR210 robotic arm, currently driven by an RMPFlow motion policy however will be switched to a unique controller
#that designed in SIMULINK/MATLAB


from typing import Optional

import numpy as np
from omni.isaac.core.articulations import Articulation
from omni.isaac.core.prims import XFormPrim
from omni.isaac.core.utils.prims import get_prim_at_path
import isaacsim.robot_motion.motion_generation as mg
from isaacsim.robot.manipulators.grippers import SurfaceGripper


class KR210RMPFlowController(mg.MotionPolicyController):
    

    def __init__(self, name: str, robot_articulation: Articulation, physics_dt: float = 1.0 / 60.0) -> None:
        self.rmp_flow_config = mg.interface_config_loader.load_supported_motion_policy_config("Kuka_KR210", "RMPflow")
        self.rmp_flow = mg.lula.motion_policies.RmpFlow(**self.rmp_flow_config)
        self.articulation_rmp = mg.ArticulationMotionPolicy(robot_articulation, self.rmp_flow, physics_dt)

        mg.MotionPolicyController.__init__(self, name=name, articulation_motion_policy=self.articulation_rmp)
        self._default_position, self._default_orientation = robot_articulation.get_world_pose()
        self._motion_policy.set_robot_base_pose(
            robot_position=self._default_position, robot_orientation=self._default_orientation
        )

    def reset(self) -> None:
        mg.MotionPolicyController.reset(self)
        self._motion_policy.set_robot_base_pose(
            robot_position=self._default_position, robot_orientation=self._default_orientation
        )


class RoboticArm:
    

    HOVER_CLEARANCE_Z = 0.20
    PICK_CLEARANCE_Z = 0.05
    ARRIVE_TOL = 0.03
    GRIP_ARRIVE_TOL = 0.05
    GRIP_DWELL_TIMEOUT = 1800     
    SETTLE_TICKS = 45             

    def __init__(
        self,
        prim_path: str,
        tool0_path: str,
        gripper_link_path: str,
        home_position: np.ndarray,
        target_orientation: np.ndarray,
        physics_dt: float = 1.0 / 60.0,
        max_grip_distance: float = 0.1,
        name: str = "kuka_robot",
    ):
        self._tool0_path = tool0_path
        self._gripper_link_path = gripper_link_path
        self._gripper_path = f"{gripper_link_path}/SurfaceGripper"
        self._home_position = home_position
        self._target_orientation = target_orientation
        self._physics_dt = physics_dt
        self._max_grip_distance = max_grip_distance

        
        self._articulation = Articulation(prim_path=prim_path, name=name)

        self._controller: Optional[KR210RMPFlowController] = None
        self._gripper: Optional[SurfaceGripper] = None
        self._ee_prim: Optional[XFormPrim] = None
        self._gripper_xform: Optional[XFormPrim] = None
        self._gripper_offset = np.array([0.0, 0.0, 0.0])

        self._phase = "HOME"
        self._emergency = False
        self._gripper_dwell = 0
        self._settle_counter = 0
        self._last_gripper_action = "OPEN"

        self._box_target: Optional[np.ndarray] = None
        self._drop_target: Optional[np.ndarray] = None

    @property
    def articulation(self) -> Articulation:
        
        return self._articulation

    def initialize(self) -> None:
        
        self._articulation.initialize()

        self._controller = KR210RMPFlowController(
            name="kr210_rmpflow_controller",
            robot_articulation=self._articulation,
            physics_dt=self._physics_dt,
        )

        self._ee_prim = XFormPrim(self._tool0_path)
        self._gripper_xform = XFormPrim(self._gripper_path)

        self._gripper = SurfaceGripper(
            end_effector_prim_path=self._gripper_link_path,
            surface_gripper_path=self._gripper_path,
        )
        self._gripper.initialize()
        self._gripper.set_default_state(opened=True)

        grip_prim = get_prim_at_path(self._gripper_path)
        if grip_prim.IsValid() and grip_prim.HasAttribute("isaac:maxGripDistance"):
            grip_prim.GetAttribute("isaac:maxGripDistance").Set(self._max_grip_distance)

    @property
    def emergency(self) -> bool:
        return self._emergency

    @emergency.setter
    def emergency(self, active: bool) -> None:
        self._emergency = active

    @property
    def is_idle(self) -> bool:
        return self._phase == "IDLE_WAIT"

    @property
    def current_phase(self) -> str:
        return self._phase

    def start_cycle(self, box_position: np.ndarray, drop_position: np.ndarray) -> bool:
        
        if not self.is_idle:
            return False
        self._box_target = np.asarray(box_position, dtype=np.float64) + np.array([0.0, 0.0, self.PICK_CLEARANCE_Z])
        self._drop_target = np.asarray(drop_position, dtype=np.float64)
        self._phase = "TO_HOVER_PICK"
        return True

    def update(self) -> None:
        
        if self._emergency:
            
            return

        current_ee_pos, _ = self._ee_prim.get_world_pose()
        current_gripper_pos, _ = self._gripper_xform.get_world_pose()

        target_position = None
        gripper_command = None

        if self._phase == "HOME":
            target_position = self._home_position
            if np.linalg.norm(self._home_position - current_ee_pos) < self.ARRIVE_TOL:
                self._calibrate_gripper_offset(current_ee_pos, current_gripper_pos)
                self._phase = "IDLE_WAIT"

        elif self._phase == "IDLE_WAIT":
            pass  

        elif self._phase == "TO_HOVER_PICK":
            hover = self._hover_above(self._box_target)
            target_position = hover
            if np.linalg.norm(hover - current_ee_pos) < self.ARRIVE_TOL:
                self._phase = "DESCEND_PICK"

        elif self._phase == "DESCEND_PICK":
            target_position = self._box_target
            
            delta = self._box_target - current_gripper_pos
            if np.linalg.norm(delta) < self.GRIP_ARRIVE_TOL:
                gripper_command = "CLOSE"
                self._gripper_dwell += 1
                if self._gripper.is_closed() or self._gripper_dwell > self.GRIP_DWELL_TIMEOUT:
                    self._gripper_dwell = 0
                    self._settle_counter = 0
                    self._phase = "SETTLE"
            else:
                self._gripper_dwell = 0

        elif self._phase == "SETTLE":
            gripper_command = "CLOSE"
            target_position = self._box_target
            self._settle_counter += 1
            if self._settle_counter > self.SETTLE_TICKS:
                self._settle_counter = 0
                self._phase = "LIFT"

        elif self._phase == "LIFT":
            gripper_command = "CLOSE"
            hover = self._hover_above(self._box_target)
            target_position = hover
            if np.linalg.norm(hover - current_ee_pos) < self.ARRIVE_TOL:
                self._phase = "TO_HOVER_DROP"

        elif self._phase == "TO_HOVER_DROP":
            gripper_command = "CLOSE"
            hover = self._hover_above(self._drop_target)
            target_position = hover
            if np.linalg.norm(hover - current_ee_pos) < self.ARRIVE_TOL:
                self._phase = "DESCEND_DROP"

        elif self._phase == "DESCEND_DROP":
            gripper_command = "CLOSE"
            drop_land = self._drop_target + np.array([0.0, 0.0, 0.01])
            target_position = drop_land
            if np.linalg.norm(drop_land - current_ee_pos) < self.ARRIVE_TOL:
                self._phase = "RELEASE"

        elif self._phase == "RELEASE":
            gripper_command = "OPEN"
            self._phase = "IDLE_WAIT"

        self._apply_gripper_command(gripper_command)

        if target_position is not None:
            actions = self._controller.forward(
                target_end_effector_position=target_position,
                target_end_effector_orientation=self._target_orientation,
            )
            self._articulation.apply_action(actions)

    def _hover_above(self, target: np.ndarray) -> np.ndarray:
        return np.array([target[0], target[1], target[2] + self.HOVER_CLEARANCE_Z])

    def _calibrate_gripper_offset(self, tool0_pos: np.ndarray, gripper_pos: np.ndarray) -> None:
       
        self._gripper_offset = -(gripper_pos - tool0_pos)

    def _apply_gripper_command(self, command: Optional[str]) -> None:
        if command == "OPEN" and self._last_gripper_action != "OPEN":
            self._gripper.open()
            self._last_gripper_action = "OPEN"
            self._gripper_dwell = 0
        elif command == "CLOSE" and self._last_gripper_action != "CLOSE":
            self._gripper.close()
            self._last_gripper_action = "CLOSE"
