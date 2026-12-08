# Digital Twin Factory Simulation Project

This document provides information about the aim, components, and phases of this project.


## Project Overview
This is a **Digital Twin** project at its core, simulating a factory environment. The system processes two boxes of different heights that must be sorted autonomously based on their dimensions without human intervention.


## System Components & Tools
* **Virtual PLC:** Responsible for decision-making and control logic.
  * Logic developed in **Siemens TIA Portal**.
  * Simulated using **S7-PLCSIM Advanced**.
* **Robotic Arm and Controller:** A **KUKA KR210** handles the pick and place sorting mechanism. **RMPFlow** plans the motion, and custom joint controllers track the resulting joint targets.
* **Camera Sensor:** Measures the heights and detects the positions of the boxes.
* **Belt Motor, Drive and Controller:** A DC equivalent motor model, driven by a simulated drive with a closed loop speed controller, operates the conveyor belts.
* **MATLAB/Simulink:** Used to design and tune the custom controllers offline (see *Control System Design*).
* **Simulation Environment:** Powered by **NVIDIA Isaac Sim**.
* **HMI (planned, end of Phase 1):** Operator panel for status, alarms and start/stop commands.

> **Note:** Scalability and real world industrial safety standards are taken into account throughout the system architecture.


## Operational Cycle Workflow
A single operational cycle proceeds as follows:

1. **Arrival:** Boxes arrive at the pick up zone via the main conveyor belt.
2. **Detection:** The main conveyor stops, and the vision system captures the coordinates and heights of the incoming boxes.
3. **Decision:** The PLC evaluates the sensor data to classify the boxes as either tall or short.
4. **Sorting:** The robotic arm transfers the boxes to their designated side belts based on commands from the PLC.
5. **Cycle Completion:** Once sorted onto the continuously running side belts, the cycle finishes, and a new pair of boxes arrives.


## Control System Design
Controllers will be designed **offline** in MATLAB/Simulink and then implemented in Python as objects inside the digital twin. There is no live co-simulation between Simulink and Isaac Sim.


## Current Status
Building mathematical models related to DC motor in MATLAB/SIMULINK. Additional documents will be added related to this.
Adjusting PLC program and updating IOMAP regarding to these updates.


## Project Phases

### Phase 1: Core Autonomous Execution
* Implement the baseline workflow described above.
* **Target:** The cycle must run completely autonomously for **10 continuous minutes** (excluding emergency stop states).
* Once the workflow and the requirements above are complete, add an **HMI panel**: status, alarms, production counters and start/stop/reset commands. The HMI only sends requests. The PLC still checks every interlock and makes the decisions.

### Phase 2: Real-World Condition Simulation & Robustness
* Introduce realistic operational noise and disruptions by applying **Gaussian noise** within Isaac Sim.
* Integrate **Digital Signal Processing (DSP)** techniques and filter algorithms to mitigate sensor/electrical disturbances.
* **Target:** Achieve **10 continuous minutes** of stable autonomous operation under noisy, real world conditions.

### Phase 3: Predictive Maintenance with Synthetic Data
* Apply a **degradation model** to the robotic arm (e.g. joint friction that increases over time), so the arm gradually jerks more and needs more torque.
* Collect selected signals from the arm during the operational cycle (e.g. joint friction, motor current) as **synthetic data**.
* Filter the data and train an ML model (**1D-CNN-LSTM**) to predict an upcoming breakdown of the robotic arm.
* Model details (hyperparameters, training setup) are still to be determined.