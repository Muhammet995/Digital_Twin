# Architecture

Technical overview of the code in this repository: what each part does, how they fit together, and the conventions to know before changing anything. Project goals and phases are in [README.md](../README.md). The PLC ↔ Python data interface is in [plc/IOMAP.md](../plc/IOMAP.md).

---

## Overview

A **digital twin factory sorting cell** built on NVIDIA Isaac Sim 5.1.0.

A virtual Siemens PLC (TIA Portal program running under S7-PLCSIM Advanced) is the master controller. Two boxes of different heights arrive on the main conveyor, the belt stops, a depth camera measures their positions and heights, the PLC classifies them as tall or short, and a KUKA KR210 arm with a vacuum surface gripper moves each box to its side belt.

**The PLC is the master.** The Python side never decides anything on its own: it reads PLC tags, feeds them into the subsystem objects, and writes back only sensor results and handshake bits. This mirrors a real cell, where field devices (drives, cameras, robot controllers) execute commands and report status, and the sequencing logic lives in the PLC.

---

## Repository layout

| Path | Contents |
|---|---|
| `digital_twin.py` | Main entry point. Boots Isaac Sim, loads the factory scene, creates the subsystem objects and runs the PLC driven loop. **Prototype:** written before the current PLC interface, it will be reworked (see below). |
| `objects/` | One class per subsystem, used by `digital_twin.py` (imported as `objects.<module>`; a namespace package, no `__init__.py`). |
| `objects/robot_arm.py` | `RoboticArm`: KR210 + `SurfaceGripper` pick and place state machine, driven by RMPFlow. |
| `objects/belt_motor.py` | `ConveyorMotor`: DC equivalent electromechanical motor model + VFD ramp + e-stop brake, driving the OmniGraph conveyor velocities. |
| `objects/vision_system.py` | `VisionSystem`: depth camera ROI box detection, unprojected to world coordinates. |
| `objects/plc_interface.py` | `PLCInterface`: thin `python-snap7` wrapper (bool / REAL / XYZ-coordinate reads and writes). |
| `plc/` | `Sorting Automation.zap20` (TIA Portal V20 project archive) and `IOMAP.md` (PLC ↔ Python interface map). |
| `scenes/` | USD scenes. `factory_setup.usd` is the full cell; the others belong to the sandbox scripts in `test/`. |
| `test/` | Standalone single subsystem sandbox scripts, each with its own scene (`robot_test.py`, `camera_test.py`, `belt_motor_test.py`). Subsystem behaviour was prototyped here before being ported into `objects/`. These are not automated tests and do not import from `objects/`. |

---

## Running

Every script imports `isaacsim` / `omni.*`, so it must run under Isaac Sim's bundled Python (`python.bat` in the Isaac Sim install), not a system Python. Third-party packages (`python-snap7`, `opencv-python`) must be installed into that interpreter.

```
C:\isaac-sim\python.bat C:\isaac-sim-projects\digital_twin.py          # needs PLCSIM, see plc/IOMAP.md
C:\isaac-sim\python.bat C:\isaac-sim-projects\test\robot_test.py       # sandboxes need no PLC
C:\isaac-sim\isaac-sim.bat                                             # GUI, to edit or inspect a scene
```

There is no build or automated test tooling yet. Changes are validated by running against Isaac Sim (+ PLCSIM for `digital_twin.py`) and watching the console output and the `debug_vision_feed.jpg` image written by the vision code.

---

## Integration loop (`digital_twin.py`, prototype)

> This describes the current prototype script. It predates the interface in [plc/IOMAP.md](../plc/IOMAP.md) and uses older DB offsets and tag names; it will be rewritten against the IOMAP once the PLC program and the controllers are built.

**Boot:** `SimulationApp` → enable the `conveyor`, `surface_gripper` and `sensors.physics` extensions → open `scenes/factory_setup.usd` → `World()` → construct `RoboticArm` and add its articulation to the scene **before** `world.play()` → a few warm up steps → `initialize()` the arm, motor and vision → connect `PLCInterface`.

**Per tick:**

- **Conveyor:** read the e-stop bit and the ladder-gated `run_speed` from the PLC → `motor.set_emergency()` / `set_target_speed()` → `motor.update(dt)`. Python never writes the conveyor DB, so it never fights the PLC for a tag.
- **Vision:** `is_object_present()` runs every tick and sets `Arrived` on the rising edge. The full `capture()` runs only while the PLC requests it, retrying each tick until both boxes are detected, then writes both coordinates to DB1.
- **Robot:** while the arm is idle, the PLC's tall/short command bits select which box and drop coordinates go to `start_cycle()`. When a cycle completes, Python reports it back with a handshake bit (pulsed bits are held for one tick so the PLC scan sees them).
- **Failsafe:** any exception in the loop sets the belt target speed to 0 and keeps stepping, so a PLC disconnect or a vision crash never leaves the belts running (fail safe default).

---

## Subsystems

### `RoboticArm`

- Phases: `HOME → IDLE_WAIT → TO_HOVER_PICK → DESCEND_PICK → SETTLE → LIFT → TO_HOVER_DROP → DESCEND_DROP → RELEASE → IDLE_WAIT`.
- Motion uses Isaac Sim's built in, pre tuned RMPFlow configuration for this robot (`load_supported_motion_policy_config("Kuka_KR210", "RMPflow")`), so the robot description (URDF + Lula YAML) comes from the SDK.
- Targets are **world-frame**: RMPFlow already knows the base pose, so no base offset subtraction is done.
- Grip readiness is judged at the vacuum cup's position, not at `tool0`.
- `emergency = True` makes `update()` issue no new command, freezing the arm in place; it resumes the same phase once cleared (modelled on an IEC 60204-1 Category 1 stop).

### `ConveyorMotor`

- Integrates armature current and shaft speed with explicit Euler each tick (DC equivalent model).
- Load inertia comes from the real mass of whatever rigid body a `ContactSensor` on `/World/ConveyorTrack/Belt` reports.
- One lumped motor drives all four belt velocity attributes.

### `VisionSystem`

- Two tier design: presence detection counts partial boxes, while `capture()` rejects any contour touching the ROI edge, because a partial silhouette would bias the centroid.
- Depth is the median over an eroded core of each blob (robust to edge pixels).
- World XYZ comes from pinhole unprojection through the camera's ROS view matrix.

### `PLCInterface`

- `write_bool` does **read-modify-write**, because several unrelated bits share one DB byte. Writing the whole byte blindly would clear bits owned by the PLC.
- All DBs it accesses must have optimized block access disabled and PUT/GET enabled (see [plc/IOMAP.md](../plc/IOMAP.md)).

---

## Conventions

- **Prim paths are hardcoded strings** (`/World/kr210_l150`, `/World/Camera`, `/World/ConveyorTrack*/...`, `/World/ConveyorTrack/Belt`). They must match the names in the loaded scene: renaming a prim means updating the constant, and vice versa.
- **File paths are absolute** (`C:\isaac-sim-projects\scenes\...`, the debug image output), so the repository is expected at `C:\isaac-sim-projects` until these become relative to `__file__`.
- **Calibration is scene specific.** The `VisionSystem` defaults (`roi`, `empty_belt_depth`, `focal_length_px`, `principal_point`, area thresholds) and `EE_INITIAL_POS` / `TARGET_ORIENTATION` are tuned to the current camera and robot placement in `factory_setup.usd`. Re-check them against the live scene before changing.
- **PLC byte offsets are load bearing.** They must match the TIA Portal project exactly; [plc/IOMAP.md](../plc/IOMAP.md) is the reference.
- The Isaac Sim SDK is vendor code and is never modified.
