#for belt motor test, in future will be seperated into different test scripts parallel to the 
#belt_motor.py object



from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False})
from omni.isaac.core.utils.extensions import enable_extension

enable_extension("isaacsim.asset.gen.conveyor")
enable_extension("isaacsim.robot.surface_gripper")
enable_extension("isaacsim.sensors.physics")

simulation_app.update()


import struct
import carb
import carb.input
import omni.appwindow
import omni.graph.core as og
import numpy as np

from omni.isaac.core import World
from omni.isaac.core.utils.stage import open_stage
from omni.isaac.core.utils.prims import get_prim_at_path
from omni.isaac.core.prims import XFormPrim
from isaacsim.sensors.physics import ContactSensor
from isaacsim.core.prims import SingleRigidPrim

USD_PATH = r"C:\isaac-sim-projects\scenes\belt_motor_test.usd"


BELT_COLLISION_PRIM_PATH = "/World/ConveyorTrack"  
BELT_CONTACT_SENSOR_PATH = BELT_COLLISION_PRIM_PATH + "/belt_contact_sensor"

MAIN_BELT_1 = "/World/ConveyorTrack/ConveyorBeltGraph/ConveyorNode.inputs:velocity"
SIDE_BELT_1 = "/World/ConveyorTrack/ConveyorBeltGraph_01/ConveyorNode.inputs:velocity"
MAIN_BELT_2 = "/World/ConveyorTrack_01/ConveyorBeltGraph/ConveyorNode.inputs:velocity"
SIDE_BELT_2 = "/World/ConveyorTrack_01/ConveyorBeltGraph_01/ConveyorNode.inputs:velocity"


R_A = 2.5             
L_A = 0.15            
K_T = 1.1             
K_E = 1.1             
J_M = 0.02            
B_M = 0.05            
GEAR_RATIO = 30.0     
PULLEY_RADIUS = 0.05  
TARGET_BELT_SPEED = 0.3  


T_RAMP = 2.0                          
MAX_ACCEL = TARGET_BELT_SPEED / T_RAMP  
I_MAX = 12.0                          


BELT_FRICTION_TORQUE = 15.0  
OMEGA_DEADZONE = 0.5  


def box_inertia_from_mass(mass_kg: float) -> float:
    
    return (mass_kg * PULLEY_RADIUS ** 2) / GEAR_RATIO ** 2


def get_box_mass_on_belt(sensor: ContactSensor) -> float:
    
    frame = sensor.get_current_frame()
    if not frame.get("in_contact", False):
        return 0.0
    for contact in frame.get("contacts", []):
        for prim_path in (contact["body0"], contact["body1"]):
            if BELT_COLLISION_PRIM_PATH in prim_path:
                continue
            try:
                return SingleRigidPrim(prim_path=prim_path).get_mass()
            except Exception:
                continue
    return 0.0


BRAKE_TORQUE = 15.0  


def voltage_for_target_speed(v_target: float) -> float:
    
    omega_target = (v_target * GEAR_RATIO) / PULLEY_RADIUS
    return omega_target * (R_A * B_M + K_T * K_E) / K_T


def coulomb_sign(x: float) -> float:
    if x > OMEGA_DEADZONE:
        return 1.0
    if x < -OMEGA_DEADZONE:
        return -1.0
    return 0.0


class ControlState:
    def __init__(self):
        self.target_speed = 0.0  
        self.ramped_speed = 0.0  
        self.show_log = False
        self.emergency_active = False  


class DcMotorModel:
    

    def __init__(self):
        self.i_a = 0.0      
        self.omega_m = 0.0  

    def step(self, v_a: float, t_load: float, dt: float, j_m: float = J_M, t_brake: float = 0.0):
        i_a_dot = (-R_A / L_A) * self.i_a - (K_E / L_A) * self.omega_m + (1.0 / L_A) * v_a
        omega_dot = (K_T / j_m) * self.i_a - (B_M / j_m) * self.omega_m \
            - (1.0 / (GEAR_RATIO * j_m)) * t_load - t_brake / j_m

        self.i_a += dt * i_a_dot
        self.i_a = max(-I_MAX, min(I_MAX, self.i_a)) 

        omega_prev = self.omega_m
        self.omega_m += dt * omega_dot
        if omega_prev * self.omega_m < 0.0:
            
            
            self.omega_m = 0.0

    def belt_speed(self) -> float:
        return (self.omega_m / GEAR_RATIO) * PULLEY_RADIUS


def main():
    print(f"Loading Digital Twin from: {USD_PATH}")
    open_stage(usd_path=USD_PATH)

    world = World()
    world.reset()

    world.play()

    for _ in range(5):
        world.step(render=True)

    dt = world.get_physics_dt()
    print(f"Physics dt: {dt:.5f} s")

    belt_contact_sensor = ContactSensor(
        prim_path=BELT_CONTACT_SENSOR_PATH,
        min_threshold=0,
        max_threshold=1.0e7,
        radius=-1,  
    )
    belt_contact_sensor.initialize()
    belt_contact_sensor.add_raw_contact_data_to_frame()  

    motor = DcMotorModel()
    control_state = ControlState()

    def on_keyboard_event(event, *args, **kwargs):
        if event.type == carb.input.KeyboardEventType.KEY_PRESS:
            if event.input == carb.input.KeyboardInput.G:
                if control_state.emergency_active:
                    print("[KEY] G ignored -> emergency stop still latched, press E to reset first")
                else:
                    control_state.target_speed = TARGET_BELT_SPEED
                    print(f"[KEY] G -> VFD ramping to {TARGET_BELT_SPEED:.2f} m/s over {T_RAMP:.1f}s")
            elif event.input == carb.input.KeyboardInput.H:
                control_state.target_speed = 0.0
                print(f"[KEY] H -> VFD ramping down to 0.00 m/s over {T_RAMP:.1f}s")
            elif event.input == carb.input.KeyboardInput.U:
                control_state.show_log = not control_state.show_log
                print(f"[KEY] U -> per-tick logging {'ON' if control_state.show_log else 'OFF'}")
            elif event.input == carb.input.KeyboardInput.E:
                if not control_state.emergency_active:
                    control_state.emergency_active = True
                    control_state.target_speed = 0.0
                    control_state.ramped_speed = 0.0  
                    print("[KEY] E -> EMERGENCY STOP latched: power cut + brake applied. Press E again to reset, then G to restart.")
                else:
                    control_state.emergency_active = False
                    print("[KEY] E -> emergency reset. Press G to restart.")
        return True

    appwindow = omni.appwindow.get_default_app_window()
    input_iface = carb.input.acquire_input_interface()
    keyboard = appwindow.get_keyboard()
    keyboard_sub = input_iface.subscribe_to_keyboard_events(keyboard, on_keyboard_event)

    belt_attrs = [
        og.Controller.attribute(MAIN_BELT_1),
        og.Controller.attribute(MAIN_BELT_2),
        og.Controller.attribute(SIDE_BELT_1),
        og.Controller.attribute(SIDE_BELT_2),
    ]

    print("--- STARTING DIGITAL TWIN PHYSICS LOOP ---")
    print("G = ramp to 0.3 m/s | H = stop | U = toggle per-tick logging | E = emergency stop / reset")
    print("Box loading is now automatic - place/move Box_2 onto the belt in the viewport and watch the current respond")

    step_count = 0

    while simulation_app.is_running():  #Main loop

        try:
            if control_state.emergency_active:
                v_a_command = 0.0  
                t_brake = BRAKE_TORQUE * coulomb_sign(motor.omega_m)  
            else:
                if control_state.ramped_speed < control_state.target_speed:
                    control_state.ramped_speed = min(control_state.target_speed, control_state.ramped_speed + MAX_ACCEL * dt)
                elif control_state.ramped_speed > control_state.target_speed:
                    control_state.ramped_speed = max(control_state.target_speed, control_state.ramped_speed - MAX_ACCEL * dt)
                v_a_command = voltage_for_target_speed(control_state.ramped_speed)
                t_brake = 0.0

            t_load = BELT_FRICTION_TORQUE * coulomb_sign(motor.omega_m)
            box_mass = get_box_mass_on_belt(belt_contact_sensor)
            j_eff = J_M + box_inertia_from_mass(box_mass)
            motor.step(v_a=v_a_command, t_load=t_load, dt=dt, j_m=j_eff, t_brake=t_brake)
            belt_speed = motor.belt_speed()

            for attr in belt_attrs:
                og.Controller.set(attr, belt_speed)

            if control_state.show_log:
                print(f"t={step_count * dt:6.2f}s  ramped_ref={control_state.ramped_speed:5.3f} m/s  "
                      f"i_a={motor.i_a:6.3f} A  omega_m={motor.omega_m:7.2f} rad/s  belt_speed={belt_speed:5.3f} m/s  "
                      f"box_mass={box_mass:6.2f} kg  "
                      f"E-STOP={'ACTIVE' if control_state.emergency_active else 'off'}")

            world.step(render=True)
            step_count += 1

        except Exception as e:

            print(f"Loop Error: {e}")

            for attr in belt_attrs:
                og.Controller.set(attr, 0.0)

            world.step(render=True)


main()