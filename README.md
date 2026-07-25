# ABB IRB 120 Simscape Digital Twin

A comprehensive MATLAB/Simulink and Simscape digital twin project for the **ABB IRB 120** industrial robotic arm. This repository houses the physical multibody model, forward/inverse kinematics verification, trajectory generation pipelines, and closed-loop Computed Torque Control (CTC) architectures—featuring a twin-engine dynamic validation setup that pits analytical models directly against physical simulation engines.

---

## 🛠️ Project Architecture & Features

* **Multibody Physical Plant:** Accurate 3D CAD-based Simscape model of the 6-DOF ABB IRB 120 industrial arm.
* **Twin-Engine Validation:** Comparative frameworks evaluating analytical Lagrangian/Newton-Euler formulations against real-time physical simulation engines.
* **Kinematics & Workspace Mapping:** Complete forward/inverse kinematics validation, numerical Jacobian extraction, and Monte Carlo workspace boundaries.
* **Trajectory Generation:** Joint-space and Cartesian-space planning supporting both cubic and quintic polynomial profiles for jerk-free motion.
* **Advanced Control:** Inverse Dynamics (Computed Torque Control) paired with custom impedance and natural frequency gain-tuning strategies.
* **Task Simulation:** End-to-end industrial surface welding task featuring a linear approach vector combined with a high-frequency sinusoidal weave.

---

## 🚀 How to Run the Project

Because Simscape relies heavily on pre-initialized rigid body trees and workspace variables, files must be executed in the exact chronological order outlined below.

### Phase 0: Initialization (Mandatory First Step)
* Run `step00_init_rigid_body_tree.m`: This script initializes the robot's URDF and loads the rigid body tree into the MATLAB workspace. *You must run this before opening any `.slx` files.*

### Phase 1: Kinematics & Workspace
* **Simulink Kinematics:** Open `step01_kinematicsForwardModel.slx`, `step01_kinematicsInverseModel.slx`, or `step01_kinematicsVelocityModel.slx`. You can adjust the variable blocks to change input coordinates manually.
* Run `step01_jacobianExtraction.m`: Processes joint coordinates and outputs the full spatial Jacobian matrix to the terminal.
* Run `step01_workspace_analysis.m`: Executes a 150-second dynamic simulation, moving the robot dynamically to map its reachable workspace.

### Phase 2: Dynamic Validation
* Run `step02_plotDynamicValidation.m`: This script automatically executes the twin-engine model (`step02_dynamicModeling.slx`), extracts torque data, and generates a 6-subplot figure comparing the Method 1 analytical torques directly against the Simscape physics engine torques.

### Phase 3: Trajectory Planning
1. Open `step03_trajectoryPlanning.slx`.
2. **Important:** This file contains four distinct trajectory architectures (Cartesian Cubic, Cartesian Quintic, Joint Cubic, Joint Quintic). They are all commented out by default. To run a specific trajectory, uncomment that specific model section (ensuring the other three remain commented out), then click run.
3. *Note:* You can modify target waypoints by opening `step03_trajectoryCartesianPlanning.m` or `step03_trajectoryJointPlanning.m`.

### Phase 4: Control System Evaluation
1. Run `step04_controlGains.m`: Initializes the Proportional ($K_p$) and Derivative ($K_d$) gain matrices.
2. Run `step04_controlScript.m`: Generates the reference trajectory and inverse kinematics targets.
3. Open & Run `step04_controlModeling.slx`: Executes the Inverse Dynamics (Computed Torque) control simulation on the physical twin.
4. Run `step04_controlPlot.m`: Generates the joint tracking error and commanded torque performance plots.

### Phase 5: Task Simulation (The Industrial Weave)
1. Run `step05_taskScript.m`: Generates a 100-point trajectory for an industrial surface welding task (linear X-axis motion with a 10 Hz sinusoidal Y-axis weave). It analytically pre-calculates positions, velocities, and accelerations to ensure kinematic stability.
2. Open & Run `step05_taskSimulation.slx`: Simulates the physical digital twin executing the generated industrial weave.
