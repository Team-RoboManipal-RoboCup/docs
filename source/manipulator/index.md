# Manipulator

The manipulator is a custom 5-DOF robotic arm engineered for dexterous object manipulation, assembly, and pick-and-place tasks in the RoboCup Smart Manufacturing League (SML) competition.

It utilizes a Yaw-Pitch-Pitch-Pitch-Roll kinematic configuration with lightweight carbon fiber composite links, high-reduction cycloidal gearboxes, a fail-safe joint braking mechanism, a parallel jaw gripper, distributed joint controller PCBs, and a ROS 2 MoveIt 2 motion planning pipeline. In addition, an AgileX Piper 6-DOF arm serves as a workbench testbed for assembling and disassembling task objects.

```{figure} assets/robotic_arm_cad_assembly.png
:name: fig_manipulator_cad
:alt: Full CAD assembly view of the 5-DOF robotic arm
:width: 80%

Full CAD assembly view of the 5-DOF robotic manipulator arm.
```

---

## Mechanical Design & End-Effector

::::{grid} 1 1 2 2
:gutter: 3

:::{grid-item-card} Cycloidal Gearbox
:link: cycloidal_gearbox
:link-type: doc

**20:1 Custom In-House Reduction**

Compact integrated cycloidal reducer geometry engineered for zero-backlash shoulder and elbow pitch torque.

{bdg-info}`20:1 Ratio` {bdg-secondary}`Mechanical`
:::

:::{grid-item-card} Carbon Fiber Links
:link: composite_links
:link-type: doc

**Composite Structural Tubes**

Lightweight carbon-fiber sandwich structure replacing legacy aluminium links for maximum bending stiffness.

{bdg-info}`Composites` {bdg-secondary}`Lightweight`
:::

:::{grid-item-card} Joint Braking Mechanism
:link: locking_mechanism
:link-type: doc

**0 W Failsafe Solenoid Lock**

Push-pull solenoid pin-slot brake sustaining 3–4 Nm holding torque without continuous power draw.

{bdg-info}`Failsafe` {bdg-secondary}`3–4 Nm`
:::

:::{grid-item-card} Gripper Mechanism
:link: gripper
:link-type: doc

**Rack-and-Pinion Conformal Gripper**

Parallel jaw end-effector lined with compliant TPU fingers for secure grasp geometry across competition bricks.

{bdg-info}`End-Effector` {bdg-secondary}`TPU Jaws`
:::

::::

---

## Electronics, Actuation & Control

::::{grid} 1 1 2 2
:gutter: 3

:::{grid-item-card} Joint Controller PCB
:link: joint_pcb
:link-type: doc

**Distributed Per-Joint Node (`ENCODER_USB`)**

Custom KiCad controller PCB handling per-joint encoder acquisition, USB communication, and actuation interface.

{bdg-warning}`KiCad PCB` {bdg-secondary}`Distributed`
:::

:::{grid-item-card} Joint Actuators & Motor Drivers
:link: motors_and_drivers
:link-type: doc

**BLDC, Steppers & Dynamixel Servos**

Turbro D3548 EVO BLDC shoulder/base motors paired with Dynamixel AX-18A / AX-12A wrist actuators and driver stages.

{bdg-warning}`Actuation` {bdg-secondary}`BLDC & Dynamixel`
:::

::::

---

## Kinematics, Motion Planning & Workbench

::::{grid} 1 1 3 3
:gutter: 3

:::{grid-item-card} Kinematics & Dynamics
:link: kinematics_and_dynamics
:link-type: doc

**PoE & Recursive Newton-Euler**

URDF-driven Product of Exponentials kinematics, rigid-body lumping, and worst-case dynamic torque optimization.

{bdg-primary}`Math & Solver` {bdg-secondary}`PoE / RNE`
:::

:::{grid-item-card} Motion Planning (MoveIt 2)
:link: motion_planning
:link-type: doc

**5-DOF Arm + Base Integration**

MoveIt 2 planning pipeline, dynamic Gazebo station relay, and collision-aware pick-and-place trajectory generation.

{bdg-primary}`ROS 2` {bdg-secondary}`MoveIt 2`
:::

:::{grid-item-card} Workbench Arm (AgileX Piper)
:link: workbench_arm
:link-type: doc

**6-DOF Station Assembly Arm**

Stationary AgileX Piper arm performing precision toy assembly and disassembly tasks on the SML workbench.

{bdg-primary}`6-DOF Station` {bdg-secondary}`Pick & Place`
:::

::::

---

## Technical Specifications & Bill of Materials (BOM)

| Component | Specification | Notes / Purpose |
| :--- | :--- | :--- |
| **Kinematics** | Yaw-Pitch-Pitch-Pitch-Roll (5 DOF) | Dexterous workspace reaching with low mass |
| **2nd & 3rd DOF Actuators** | Turbro D3548 EVO 300kV BLDC | Primary lifting torque for base and shoulder pitch joints |
| **2nd & 3rd DOF Gearboxes** | Custom In-House Cycloidal (20:1) | Integrated directly into the housing of the link |
| **4th DOF Actuator** | Dynamixel AX-18A | Wrist pitch actuation |
| **5th DOF Actuator** | Dynamixel AX-12A | End-effector roll actuation |
| **2nd to 3rd DOF Link** | Carbon Fiber Composite Tubes | Lightweight sandwich structure for bending stiffness |
| **Joint Bearings** | Deep Groove Ball Bearings | Distributes payload and radial stress away from motor shafts |
| **Mounting Hardware** | Knurled Brass Heat Press Inserts | Repeatable, non-destructive modular assembly |
| **Failsafe Brake** | Push-Pull Solenoid Pin-Slot | 0W holding brake sustaining 3–4 Nm torque |
| **End-Effector** | Rack-and-Pinion Gripper | TPU-lined jaws for conforming grip |

```{toctree}
:maxdepth: 2
:caption: Mechanical Design
:hidden:

cycloidal_gearbox
composite_links
locking_mechanism
gripper
```

```{toctree}
:maxdepth: 2
:caption: Electronics & Actuation
:hidden:

joint_pcb
motors_and_drivers
```

```{toctree}
:maxdepth: 2
:caption: Planning & Workbench
:hidden:

kinematics_and_dynamics
motion_planning
workbench_arm
```
