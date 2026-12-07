#Currently using RMPFlow policy, main reason of the lenght(and complication) of the script is the relationship between
#surface gripper and robotic arm's physical parts in isaac-sim. Had to try different approaches to make it work
#but still hard to understand why it worked. Not sure if i need to adjust anything for the sake of simplification,
#currently works fine. Controller and test environment will be updated once the unique controller implemented.

from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False})
from omni.isaac.core.utils.extensions import enable_extension

enable_extension("isaacsim.asset.gen.conveyor")
enable_extension("isaacsim.robot.surface_gripper")

simulation_app.update()


import numpy as np
import carb.input
import omni.appwindow
from pxr import Usd, UsdGeom

from omni.isaac.core import World
from omni.isaac.core.utils.stage import open_stage
from omni.isaac.core.utils.prims import get_prim_at_path
from omni.isaac.core.prims import XFormPrim

from omni.isaac.core.articulations import Articulation
import isaacsim.robot_motion.motion_generation as mg


def quat_rotate(q_wxyz: np.ndarray, v: np.ndarray) -> np.ndarray:
    
    w = q_wxyz[0]
    qv = q_wxyz[1:4]
    t = 2.0 * np.cross(qv, v)
    return v + w * t + np.cross(qv, t)


def get_prim_top_surface_z(stage, prim_path: str) -> float:
   
    prim = stage.GetPrimAtPath(prim_path)
    bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_], useExtentsHint=True)
    world_bound = bbox_cache.ComputeWorldBound(prim)
    return world_bound.ComputeAlignedRange().GetMax()[2]



USD_PATH = r"C:\isaac-sim-projects\scenes\robot_test.usd"

PRINT_COORD_DEBUG = False  # x y z alignment already confirmed, might be used again in future 


ee_initial_pos = np.array([1.4136857149282827, 2.239839839336894, 1.1329973385338248])
TARGET_ORIENTATION = np.array([0.7071, 0.0, 0.7071, 0.0])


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


BOX_PRIM_PATH = "/World/Box_1"               
DROP_MARKER_PRIM_PATH = "/World/DropTarget"  


def main():
    print(f"Loading Digital Twin from: {USD_PATH}")
    open_stage(usd_path=USD_PATH)

    world = World()
    world.reset()

    kuka_arm = Articulation(prim_path="/World/kr210_l150", name="kuka_robot")
    world.scene.add(kuka_arm)

    world.play()

    for _ in range(5):
        world.step(render=True)

    stage = world.scene.stage

    box_xform = XFormPrim(BOX_PRIM_PATH)
    drop_xform = XFormPrim(DROP_MARKER_PRIM_PATH)
    TEST_BOX_POSITION, _ = box_xform.get_world_pose()
    TEST_DROP_POSITION, _ = drop_xform.get_world_pose()
    TEST_BOX_TOP_Z = get_prim_top_surface_z(stage, BOX_PRIM_PATH)
    print(f"[TEST COORDS] {BOX_PRIM_PATH} world pose = {TEST_BOX_POSITION}")
    print(f"[TEST COORDS] {DROP_MARKER_PRIM_PATH} world pose = {TEST_DROP_POSITION}")
    print(f"[TEST COORDS] {BOX_PRIM_PATH} bounding-box top surface Z = {TEST_BOX_TOP_Z} (pivot Z was {TEST_BOX_POSITION[2]})")

    
    _box_prim = stage.GetPrimAtPath(BOX_PRIM_PATH)
    _box_schemas = list(_box_prim.GetAppliedSchemas()) if _box_prim.IsValid() else []
    print(f"[PHYSICS CHECK] {BOX_PRIM_PATH} applied API schemas = {_box_schemas}")
    _has_rigid_body = any("RigidBodyAPI" in s for s in _box_schemas)
    _has_collision = any("CollisionAPI" in s for s in _box_schemas)
    if not _has_rigid_body or not _has_collision:
        print(f"[PHYSICS CHECK] WARNING: {BOX_PRIM_PATH} is missing "
              f"{'RigidBodyAPI ' if not _has_rigid_body else ''}"
              f"{'CollisionAPI' if not _has_collision else ''} - SurfaceGripper "
              f"cannot form an attachment to a prim that isn't a proper physics body,")
        print(f"[PHYSICS CHECK]   regardless of how close the cup gets. Add Rigid Body + Collider "
              f"to {BOX_PRIM_PATH} in the Property panel (or via Add > Physics) and re-save the USD.")

   
    for _label, _pos in ((BOX_PRIM_PATH, TEST_BOX_POSITION), (DROP_MARKER_PRIM_PATH, TEST_DROP_POSITION)):
        if np.linalg.norm(_pos) < 0.05:
            print(f"[WARNING] {_label} world pose {_pos} is suspiciously close to the stage origin -")
            print(f"[WARNING]   this prim was very likely never repositioned in the scene. Check its")
            print(f"[WARNING]   Transform in the Isaac Sim viewport before trusting this test run.")

    print("Booting RMPFlow Motion Generator...")
    kuka_arm.initialize()

    rmpflow_controller = KR210RMPFlowController(
        name="kr210_rmpflow_controller",
        robot_articulation=kuka_arm,
        physics_dt=1.0 / 60.0,
    )
    print("SUCCESS: RMPFlow Motion Generator Loaded for Kuka_KR210!")


    ee_prim = XFormPrim("/World/kr210_l150/tool0")
    link6_xform = XFormPrim("/World/kr210_l150/link_6")


    from isaacsim.robot.manipulators.grippers import SurfaceGripper

    GRIPPER_PATH = "/World/kr210_l150/link_6/SurfaceGripper"

    vacuum_gripper = SurfaceGripper(
        end_effector_prim_path="/World/kr210_l150/link_6", 
        surface_gripper_path=GRIPPER_PATH, 
    )  

    vacuum_gripper.initialize()
    vacuum_gripper.set_default_state(opened=True)

    from isaacsim.robot.surface_gripper.impl import GripperView
    gripper_view = GripperView(paths=GRIPPER_PATH)

    grip_prim = stage.GetPrimAtPath(GRIPPER_PATH)
    if grip_prim.IsValid() and grip_prim.HasAttribute("isaac:maxGripDistance"):
        
        grip_prim.GetAttribute("isaac:maxGripDistance").Set(0.3)
        print(f"[GRIPPER CONFIG] isaac:maxGripDistance set - readback = "
              f"{grip_prim.GetAttribute('isaac:maxGripDistance').Get()}")
    else:
        
        print(f"[GRIPPER CONFIG] WARNING: {GRIPPER_PATH} has no 'isaac:maxGripDistance' attribute (valid={grip_prim.IsValid()}).")
        if grip_prim.IsValid():
            candidates = [a.GetName() for a in grip_prim.GetAttributes()
                          if "grip" in a.GetName().lower() or "distance" in a.GetName().lower()]
            print(f"[GRIPPER CONFIG] candidate attributes on this prim: {candidates}")
            print(f"[GRIPPER CONFIG] ALL attributes on this prim: {[a.GetName() for a in grip_prim.GetAttributes()]}")

    
    if grip_prim.IsValid():
        _grip_schemas = list(grip_prim.GetAppliedSchemas())
        print(f"[GRIPPER CONFIG] SurfaceGripper prim applied API schemas = {_grip_schemas}")
        _grip_attrs_all = {a.GetName(): a.Get() for a in grip_prim.GetAttributes()}
        print(f"[GRIPPER CONFIG] full SurfaceGripper attribute set (incl. unset) = {_grip_attrs_all}")

        
        print(f"[GRIPPER CONFIG] prim typeName = '{grip_prim.GetTypeName()}' (should be 'IsaacSurfaceGripper')")
        _attach_rel = grip_prim.GetRelationship("isaac:attachmentPoints")
        _attach_targets = list(_attach_rel.GetTargets()) if _attach_rel else []
        print(f"[GRIPPER CONFIG] isaac:attachmentPoints targets = {_attach_targets}")

   
    gripper_xform = XFormPrim(GRIPPER_PATH)
    GRIPPER_OFFSET = np.array([0.0, 0.0, 0.0])

    gripper_dwell_counter = 0
    last_gripper_action = "OPEN"
    pick_phase = "HOME"
    prev_joint_positions = None  
    settle_counter = 0
    SETTLE_TICKS = 45  
    diag_tick = 0
    axis_alignment_checked = False
    print("SUCCESS: Modern Object-Oriented Gripper Initialized with Edge-Triggering!")

    key_r_pressed = False

   
    emergency_active = False

    def _on_keyboard_event(event):
        nonlocal key_r_pressed, emergency_active
        if event.type == carb.input.KeyboardEventType.KEY_PRESS:
            if event.input == carb.input.KeyboardInput.R:
                key_r_pressed = True
            elif event.input == carb.input.KeyboardInput.B:
                emergency_active = not emergency_active
                if emergency_active:
                    print("[E-STOP] 'B' pressed - EMERGENCY STOP ENGAGED. Arm will freeze in place.")
                else:
                    print("[E-STOP] 'B' pressed - emergency cleared. Resuming from current phase.")
        return True

    appwindow = omni.appwindow.get_default_app_window()
    keyboard = appwindow.get_keyboard()
    input_iface = carb.input.acquire_input_interface()
    keyboard_sub = input_iface.subscribe_to_keyboard_events(keyboard, _on_keyboard_event)
    print("Press 'R' to run a pick-and-place cycle. Press 'B' to toggle an emergency stop.")

    print("--- STARTING DIGITAL TWIN PHYSICS LOOP ---")

    while simulation_app.is_running():  #Main loop
        
        try:

            if emergency_active:
               world.step(render=True)
               continue

            HOVER_CLEARANCE_Z = 0.20
            ARRIVE_TOL = 0.03
            
            GRIP_ARRIVE_TOL = 0.05
            
            PICK_CLEARANCE_Z = 0.05

            current_ee_pos, _ = ee_prim.get_world_pose()
            current_gripper_pos, _ = gripper_xform.get_world_pose()  

            target_position = None
            gripper_command = None

           
            box_surface_pos = np.array([TEST_BOX_POSITION[0], TEST_BOX_POSITION[1], TEST_BOX_TOP_Z])
            box_contact = box_surface_pos + GRIPPER_OFFSET
            box_target = box_contact + np.array([0.0, 0.0, PICK_CLEARANCE_Z])
            drop_target = TEST_DROP_POSITION
            hover_above_box = np.array([box_target[0], box_target[1], box_target[2] + HOVER_CLEARANCE_Z])
            hover_above_drop = np.array([drop_target[0], drop_target[1], drop_target[2] + HOVER_CLEARANCE_Z])
            drop_land = np.array([drop_target[0], drop_target[1], drop_target[2] + 0.01])

            diag_tick += 1

            
            if PRINT_COORD_DEBUG and diag_tick % 15 == 0 and pick_phase in ("TO_HOVER_PICK", "DESCEND_PICK", "TO_HOVER_DROP", "DESCEND_DROP"):
               if pick_phase in ("TO_HOVER_PICK", "DESCEND_PICK"):
                  active_target = box_target if pick_phase == "DESCEND_PICK" else hover_above_box
                  raw_label, raw_value = BOX_PRIM_PATH, TEST_BOX_POSITION
               else:
                  active_target = drop_land if pick_phase == "DESCEND_DROP" else hover_above_drop
                  raw_label, raw_value = DROP_MARKER_PRIM_PATH, TEST_DROP_POSITION
               cup_delta = active_target - current_gripper_pos
               print(f"[COORD DEBUG] phase={pick_phase}")
               print(f"[COORD DEBUG]   gripper cup (robot edge) world pos = {current_gripper_pos}")
               print(f"[COORD DEBUG]   target sent to controller          = {active_target}")
               print(f"[COORD DEBUG]   raw {raw_label} world pos = {raw_value}")
               print(f"[COORD DEBUG]   delta (target - cup) dx={cup_delta[0]:.4f} dy={cup_delta[1]:.4f} dz={cup_delta[2]:.4f}")

            
            if not axis_alignment_checked and pick_phase == "DESCEND_PICK":
               axis_alignment_checked = True
               _link6_pos, _link6_orient = link6_xform.get_world_pose()
               _to_box = TEST_BOX_POSITION - _link6_pos
               _to_box_norm = _to_box / np.linalg.norm(_to_box)
               print(f"[AXIS CHECK] link_6 world pos={_link6_pos} orient(wxyz)={_link6_orient}")
               print(f"[AXIS CHECK] direction from link_6 to box (normalized) = {_to_box_norm}")
               for _axis_name, _local_axis in (("X", np.array([1.0, 0.0, 0.0])),
                                                ("Y", np.array([0.0, 1.0, 0.0])),
                                                ("Z", np.array([0.0, 0.0, 1.0]))):
                  _world_dir = quat_rotate(_link6_orient, _local_axis)
                  _alignment = float(np.dot(_world_dir, _to_box_norm))
                  print(f"[AXIS CHECK]   local {_axis_name} -> world {_world_dir}  alignment with box direction = {_alignment:+.3f}")

               
               _joint_prim = stage.GetPrimAtPath("/World/kr210_l150/link_6/suction_cup/Suction_Joint")
               if _joint_prim.IsValid():
                  _local_pos0 = np.array(_joint_prim.GetAttribute("physics:localPos0").Get())
                  _local_rot0 = _joint_prim.GetAttribute("physics:localRot0").Get()
                  _local_rot0_wxyz = np.array([_local_rot0.GetReal(), *_local_rot0.GetImaginary()])
                  _joint_world_pos = _link6_pos + quat_rotate(_link6_orient, _local_pos0)
                  _joint_to_box = TEST_BOX_POSITION - _joint_world_pos
                  print(f"[JOINT POSITION CHECK] physics:localPos0 (on link_6) = {_local_pos0}")
                  print(f"[JOINT POSITION CHECK] physics:localRot0 (wxyz)      = {_local_rot0_wxyz} (non-identity means")
                  print(f"[JOINT POSITION CHECK]   the AXIS CHECK above, which assumed identity, may not reflect the")
                  print(f"[JOINT POSITION CHECK]   real forward direction - it's applied on top of link_6's orientation)")
                  print(f"[JOINT POSITION CHECK] joint's actual world position  = {_joint_world_pos}")
                  print(f"[JOINT POSITION CHECK] distance from joint to box     = {np.linalg.norm(_joint_to_box):.4f} m")
               else:
                  print("[JOINT POSITION CHECK] WARNING: Suction_Joint prim not found at expected path.")

            
            if pick_phase in ("LIFT", "TO_HOVER_DROP", "DESCEND_DROP"):
               _current_joints = kuka_arm.get_joint_positions()
               if prev_joint_positions is not None:
                  _joint_delta = np.abs(_current_joints - prev_joint_positions)
                  _max_delta_idx = int(np.argmax(_joint_delta))
                  if _joint_delta[_max_delta_idx] > 0.05:  # ~2.9 deg in one physics tick is a lot
                     print(f"[WRIST CHECK] phase={pick_phase} large joint jump: joint[{_max_delta_idx}] "
                           f"moved {np.degrees(_joint_delta[_max_delta_idx]):.2f} deg in one tick "
                           f"(all joints now: {np.degrees(_current_joints)})")
               prev_joint_positions = _current_joints

            if pick_phase == "HOME":
               target_position = ee_initial_pos
               if np.linalg.norm(ee_initial_pos - current_ee_pos) < ARRIVE_TOL:
                  
                  _tool0_pos, _ = ee_prim.get_world_pose()
                  _gripper_cup_pos, _ = gripper_xform.get_world_pose()
                  _measured_offset = _gripper_cup_pos - _tool0_pos
                  GRIPPER_OFFSET = -_measured_offset
                  print(f"[GRIPPER CALIBRATION] tool0={_tool0_pos}  SurfaceGripper={_gripper_cup_pos}")
                  print(f"[GRIPPER CALIBRATION] GRIPPER_OFFSET set to {GRIPPER_OFFSET}")
                  pick_phase = "IDLE_WAIT"
                  print("[DIAGNOSTIC] Homed. Press 'R' to run a pick-and-place cycle.")

            elif pick_phase == "IDLE_WAIT":
               
               if key_r_pressed:
                  key_r_pressed = False
                  
                  TEST_BOX_POSITION, _ = box_xform.get_world_pose()
                  TEST_DROP_POSITION, _ = drop_xform.get_world_pose()
                  TEST_BOX_TOP_Z = get_prim_top_surface_z(stage, BOX_PRIM_PATH)
                  print(f"[TEST COORDS] refreshed {BOX_PRIM_PATH} world pose = {TEST_BOX_POSITION}")
                  print(f"[TEST COORDS] refreshed {DROP_MARKER_PRIM_PATH} world pose = {TEST_DROP_POSITION}")
                  print(f"[TEST COORDS] refreshed {BOX_PRIM_PATH} top surface Z = {TEST_BOX_TOP_Z}")
                  pick_phase = "TO_HOVER_PICK"
                  print("[DIAGNOSTIC] 'R' pressed - starting pick/place cycle...")

            elif pick_phase == "TO_HOVER_PICK":
               target_position = hover_above_box
               if np.linalg.norm(hover_above_box - current_ee_pos) < ARRIVE_TOL:
                  pick_phase = "DESCEND_PICK"

            elif pick_phase == "DESCEND_PICK":
               target_position = box_target
               
               delta = box_target - current_gripper_pos

               if np.linalg.norm(delta) < GRIP_ARRIVE_TOL:
                  gripper_command = "CLOSE"
                  gripper_dwell_counter += 1

                  gripper_view.apply_gripper_action([0.5])
                  _view_status = gripper_view.get_surface_gripper_status()
                  _view_gripped = gripper_view.get_gripped_objects()

                  _raw_status = grip_prim.GetAttribute("isaac:status").Get()
                  if gripper_dwell_counter % 30 == 0:  
                     print(f"[GRIP STATUS] tick={gripper_dwell_counter} isaac:status='{_raw_status}' is_closed()={vacuum_gripper.is_closed()} "
                           f"| GripperView status={_view_status} gripped={_view_gripped}")
                  if vacuum_gripper.is_closed():
                     gripper_dwell_counter = 0
                     settle_counter = 0
                     pick_phase = "SETTLE"
                     print("[DIAGNOSTIC] Box Secured (gripper confirmed closed)! Settling before lift...")
                  elif gripper_dwell_counter > 1800:  
                     gripper_dwell_counter = 0
                     settle_counter = 0
                     pick_phase = "SETTLE"
                     print("[DIAGNOSTIC] WARNING: dwell timeout - proceeding WITHOUT a confirmed grip (is_closed() is False). Box is probably NOT attached.")
               else:
                  gripper_dwell_counter = 0

            elif pick_phase == "SETTLE":
               
               gripper_command = "CLOSE"
               target_position = box_target
               settle_counter += 1
               if settle_counter > SETTLE_TICKS:
                  settle_counter = 0
                  pick_phase = "LIFT"
                  print("[DIAGNOSTIC] Settled. Lifting...")

            elif pick_phase == "LIFT":
               gripper_command = "CLOSE"
               target_position = hover_above_box
               if np.linalg.norm(hover_above_box - current_ee_pos) < ARRIVE_TOL:
                  pick_phase = "TO_HOVER_DROP"

            elif pick_phase == "TO_HOVER_DROP":
               gripper_command = "CLOSE"
               target_position = hover_above_drop
               if np.linalg.norm(hover_above_drop - current_ee_pos) < ARRIVE_TOL:
                  pick_phase = "DESCEND_DROP"

            elif pick_phase == "DESCEND_DROP":
               gripper_command = "CLOSE"
               target_position = drop_land
               if np.linalg.norm(drop_land - current_ee_pos) < ARRIVE_TOL:
                  pick_phase = "RELEASE"

            elif pick_phase == "RELEASE":
               gripper_command = "OPEN"
               pick_phase = "IDLE_WAIT"
               print("[DIAGNOSTIC] Box Released! Press 'R' to run another cycle...")


            if gripper_command == "OPEN":
               if last_gripper_action != "OPEN":
                  vacuum_gripper.open()
                  last_gripper_action = "OPEN"
               gripper_dwell_counter = 0
               
            elif gripper_command == "CLOSE":
               if last_gripper_action != "CLOSE":
                  vacuum_gripper.close()
                  last_gripper_action = "CLOSE"

            
            if target_position is not None:
               actions = rmpflow_controller.forward(
                  target_end_effector_position=target_position,
                  target_end_effector_orientation=TARGET_ORIENTATION
               )
               kuka_arm.apply_action(actions)




            world.step(render=True)
            
        except Exception as e:
            
            print(f"Loop Error: {e}")
            
            world.step(render=True)


main()