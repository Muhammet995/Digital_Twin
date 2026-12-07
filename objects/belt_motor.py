#Will be seperated into different files as controller, driver and hardware itself as mathematicaly modelled

from typing import List, Optional

import omni.graph.core as og
from isaacsim.core.prims import SingleRigidPrim
from isaacsim.sensors.physics import ContactSensor


class ConveyorMotor:
    

    
    R_A = 2.5             
    L_A = 0.15            
    K_T = 1.1             
    K_E = 1.1             
    J_M = 0.02            
    B_M = 0.05            
    GEAR_RATIO = 30.0     
    PULLEY_RADIUS = 0.05  

    RAMP_TIME_S = 2.0          
    CURRENT_LIMIT_A = 12.0     
    FRICTION_TORQUE = 15.0     
    BRAKE_TORQUE = 15.0        
    OMEGA_DEADZONE = 0.5       

    def __init__(
        self,
        velocity_attribute_paths: List[str],
        belt_collision_prim_path: Optional[str] = None,
        max_ramp_speed: float = 1.0,
    ):
        
        self._attribute_paths = velocity_attribute_paths
        self._belt_collision_prim_path = belt_collision_prim_path
        self._max_accel = max_ramp_speed / self.RAMP_TIME_S

        self._contact_sensor: Optional[ContactSensor] = None
        self._attrs = []

        self._i_a = 0.0       
        self._omega_m = 0.0   

        self._target_speed = 0.0
        self._ramped_speed = 0.0
        self._emergency = False

    def initialize(self) -> None:
        
        self._attrs = [og.Controller.attribute(p) for p in self._attribute_paths]
        if self._belt_collision_prim_path is not None:
            sensor_path = f"{self._belt_collision_prim_path}/belt_contact_sensor"
            self._contact_sensor = ContactSensor(
                prim_path=sensor_path,
                min_threshold=0,
                max_threshold=1.0e7,
                radius=-1,  
            )
            self._contact_sensor.initialize()
            self._contact_sensor.add_raw_contact_data_to_frame()

    def set_target_speed(self, speed: float) -> None:
        
        self._target_speed = speed

    def set_emergency(self, active: bool) -> None:
        
        self._emergency = active

    @property
    def emergency(self) -> bool:
        return self._emergency

    @property
    def current_speed(self) -> float:
        return self._belt_speed()

    def _belt_speed(self) -> float:
        return (self._omega_m / self.GEAR_RATIO) * self.PULLEY_RADIUS

    def _voltage_for_target_speed(self, v_target: float) -> float:
        
        omega_target = (v_target * self.GEAR_RATIO) / self.PULLEY_RADIUS
        return omega_target * (self.R_A * self.B_M + self.K_T * self.K_E) / self.K_T

    def _coulomb_sign(self, x: float) -> float:
        if x > self.OMEGA_DEADZONE:
            return 1.0
        if x < -self.OMEGA_DEADZONE:
            return -1.0
        return 0.0

    def _box_mass_on_belt(self) -> float:
        
        if self._contact_sensor is None:
            return 0.0
        frame = self._contact_sensor.get_current_frame()
        if not frame.get("in_contact", False):
            return 0.0
        for contact in frame.get("contacts", []):
            for prim_path in (contact["body0"], contact["body1"]):
                if self._belt_collision_prim_path in prim_path:
                    continue
                try:
                    return SingleRigidPrim(prim_path=prim_path).get_mass()
                except Exception:
                    continue
        return 0.0

    def _box_inertia(self, mass_kg: float) -> float:
        
        return (mass_kg * self.PULLEY_RADIUS ** 2) / self.GEAR_RATIO ** 2

    def update(self, dt: float) -> float:
        
        if self._emergency:
            v_a_command = 0.0
            t_brake = self.BRAKE_TORQUE * self._coulomb_sign(self._omega_m)
        else:
            if self._ramped_speed < self._target_speed:
                self._ramped_speed = min(self._target_speed, self._ramped_speed + self._max_accel * dt)
            elif self._ramped_speed > self._target_speed:
                self._ramped_speed = max(self._target_speed, self._ramped_speed - self._max_accel * dt)
            v_a_command = self._voltage_for_target_speed(self._ramped_speed)
            t_brake = 0.0

        t_load = self.FRICTION_TORQUE * self._coulomb_sign(self._omega_m)
        j_eff = self.J_M + self._box_inertia(self._box_mass_on_belt())

        i_a_dot = (-self.R_A / self.L_A) * self._i_a - (self.K_E / self.L_A) * self._omega_m \
            + (1.0 / self.L_A) * v_a_command
        omega_dot = (self.K_T / j_eff) * self._i_a - (self.B_M / j_eff) * self._omega_m \
            - (1.0 / (self.GEAR_RATIO * j_eff)) * t_load - t_brake / j_eff

        self._i_a += dt * i_a_dot
        self._i_a = max(-self.CURRENT_LIMIT_A, min(self.CURRENT_LIMIT_A, self._i_a))

        omega_prev = self._omega_m
        self._omega_m += dt * omega_dot
        if omega_prev * self._omega_m < 0.0:
            
            self._omega_m = 0.0

        belt_speed = self._belt_speed()
        for attr in self._attrs:
            og.Controller.set(attr, belt_speed)

        return belt_speed
