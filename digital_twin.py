# Outdated, will be updated accordingly, once PLC program and other components of the project(controllers, objects etc.)
# have built. 

from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False})
from omni.isaac.core.utils.extensions import enable_extension

enable_extension("isaacsim.asset.gen.conveyor")
enable_extension("isaacsim.robot.surface_gripper")
enable_extension("isaacsim.sensors.physics")

simulation_app.update()

import numpy as np

from omni.isaac.core import World
from omni.isaac.core.utils.stage import open_stage

from objects.plc_interface import PLCInterface
from objects.belt_motor import ConveyorMotor
from objects.vision_system import VisionSystem
from objects.robot_arm import RoboticArm

USD_PATH = r"C:\isaac-sim-projects\scenes\factory_setup.usd"

PLC_IP = "192.168.0.1"
RACK = 0
SLOT = 1

DB_COORDINATES = 1
DB_CONVEYOR = 2
DB_SORT_PROCESS = 6

MAIN_BELT_1 = "/World/ConveyorTrack/ConveyorBeltGraph/ConveyorNode.inputs:velocity"
SIDE_BELT_1 = "/World/ConveyorTrack/ConveyorBeltGraph_01/ConveyorNode.inputs:velocity"
MAIN_BELT_2 = "/World/ConveyorTrack_01/ConveyorBeltGraph/ConveyorNode.inputs:velocity"
SIDE_BELT_2 = "/World/ConveyorTrack_01/ConveyorBeltGraph_01/ConveyorNode.inputs:velocity"

EE_INITIAL_POS = np.array([1.4136857149282827, 2.239839839336894, 1.1329973385338248])
TARGET_ORIENTATION = np.array([0.7071, 0.0, 0.7071, 0.0])


def main():
    print(f"Loading Digital Twin from: {USD_PATH}")
    open_stage(usd_path=USD_PATH)

    world = World()
    world.reset()

    robot = RoboticArm(
        prim_path="/World/kr210_l150",
        tool0_path="/World/kr210_l150/tool0",
        gripper_link_path="/World/kr210_l150/link_6",
        home_position=EE_INITIAL_POS,
        target_orientation=TARGET_ORIENTATION,
        physics_dt=1.0 / 60.0,
    )
    world.scene.add(robot.articulation)

    world.play()

    for _ in range(5):
        world.step(render=True)

    dt = world.get_physics_dt()

    print("Booting subsystems...")
    robot.initialize()

    motor = ConveyorMotor(
        velocity_attribute_paths=[MAIN_BELT_1, MAIN_BELT_2, SIDE_BELT_1, SIDE_BELT_2],
        
        belt_collision_prim_path="/World/ConveyorTrack/Belt",
    )
    motor.initialize()

    vision = VisionSystem(camera_prim_path="/World/Camera")
    vision.initialize()

    print(f"Connecting to PLC at {PLC_IP}...")
    plc = PLCInterface(PLC_IP, RACK, SLOT)
    plc.connect()
    print("SUCCESS: PLC Connected!")

    already_arrived = False
    captured_this_cycle = False
    height_sort_retry_ticks = 0
    pending_short_clear = False

    print("--- STARTING DIGITAL TWIN PHYSICS LOOP ---")

    while simulation_app.is_running():  # Main loop

        try:
            emergency = plc.read_bool(DB_CONVEYOR, 0, 0)
            run_speed = plc.read_real(DB_CONVEYOR, 6)
            height_sort = plc.read_bool(DB_SORT_PROCESS, 0, 1)
            l_robot = plc.read_bool(DB_SORT_PROCESS, 0, 2)
            s_robot = plc.read_bool(DB_SORT_PROCESS, 0, 3)

            motor.set_emergency(emergency)
            motor.set_target_speed(max(0.0, min(1.0, run_speed)))
            motor.update(dt)

           
            if vision.is_object_present():
                if not already_arrived:
                    plc.write_bool(DB_SORT_PROCESS, 0, 0, True)
                    already_arrived = True
                    captured_this_cycle = False
                    height_sort_retry_ticks = 0
                    print("[VISION] Arrived -> True")
            else:
                already_arrived = False

            
            if height_sort and not captured_this_cycle:
                height_sort_retry_ticks += 1

                
                dump_debug = (height_sort_retry_ticks % 30) == 1
                debug_path = "C:/isaac-sim-projects/debug_vision_feed.jpg" if dump_debug else None
                detections = vision.capture(debug_image_path=debug_path)
                if dump_debug:
                    print(f"[VISION] capture() attempt #{height_sort_retry_ticks}: "
                          f"{len(detections)} detections found (need >= 2)")
                if len(detections) >= 2:
                    plc.write_coordinate(DB_COORDINATES, 24, detections[0].x, detections[0].y, detections[0].z)
                    plc.write_coordinate(DB_COORDINATES, 36, detections[1].x, detections[1].y, detections[1].z)
                    captured_this_cycle = True
                    print(f"[VISION] Captured {len(detections)} boxes -> wrote coordinates")

            
            robot.emergency = emergency

            if pending_short_clear:

                
                plc.write_bool(DB_SORT_PROCESS, 0, 3, False)  
                plc.write_bool(DB_SORT_PROCESS, 0, 5, False)  
                pending_short_clear = False

            if robot.is_idle:
                if l_robot:
                    tall = plc.read_coordinate(DB_COORDINATES, 60)
                    lng_drop = plc.read_coordinate(DB_COORDINATES, 12)
                    robot.start_cycle(np.array(tall), np.array(lng_drop))
                elif s_robot:
                    short = plc.read_coordinate(DB_COORDINATES, 72)
                    shrt_drop = plc.read_coordinate(DB_COORDINATES, 0)
                    robot.start_cycle(np.array(short), np.array(shrt_drop))

            was_busy = not robot.is_idle
            robot.update()
            if was_busy and robot.is_idle:
                if l_robot:
                    plc.write_bool(DB_SORT_PROCESS, 0, 2, False)  
                elif s_robot:
                    plc.write_bool(DB_SORT_PROCESS, 0, 5, True)   
                    pending_short_clear = True

            world.step(render=True)

        except Exception as e:

            print(f"Loop Error: {e}")

            motor.set_target_speed(0.0)
            motor.update(dt)

            world.step(render=True)


main()
