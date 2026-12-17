# KARMA — RoboCup SML 2026

```{raw} html
<div class="karma-hero">
  <div>
    <span class="karma-hero-kicker">Team RoboManipal · RoboCup Industrial</span>
    <div class="karma-hero-title">Autonomous Mobile Manipulation Platform</div>
    <p class="karma-hero-subtitle">
      Engineering showcase and technical documentation for <strong>KARMA</strong>, Team RoboManipal's
      autonomous mobile manipulator built for the <strong>RoboCup Smart Manufacturing League (SML) 2026</strong>.
      Covering chassis mechanics, custom cycloidal actuation, embedded firmware, 3D perception, and automated task planning.
    </p>
    <div class="karma-hero-stats">
      <span class="karma-stat-pill">4-Wheel Mecanum Base</span>
      <span class="karma-stat-pill">5-DOF Carbon Fiber Arm</span>
      <span class="karma-stat-pill">Jetson AGX Orin · ROS 2 Humble</span>
      <span class="karma-stat-pill">Dual STM32F411 · FreeRTOS</span>
    </div>
  </div>
  <div class="karma-hero-media">
    <img src="_static/karma_hero.png" alt="KARMA autonomous mobile manipulator built by Team RoboManipal" />
  </div>
</div>
```

---

## Core Subsystems

Explore KARMA's four functional engineering subsystems:

::::{grid} 1 1 2 2
:gutter: 3

:::{grid-item-card} Mobile Base
:link: mobile_base/index
:link-type: doc

**Omnidirectional Mobility, Power & Navigation**

4-wheel independent Mecanum chassis, spring-loaded dead-wheel odometry pods, optical flow, power distribution PCB, FreeRTOS motor control, and Nav2/SLAM.

{bdg-info}`Mechanical` {bdg-info}`STM32 FreeRTOS` {bdg-info}`Nav2 & SLAM`
:::

:::{grid-item-card} Manipulator
:link: manipulator/index
:link-type: doc

**5-DOF Articulated Arm & End-Effector**

Custom 20:1 cycloidal gearboxes, carbon fiber composite links, 0 W solenoid braking, distributed joint controller PCBs, conformal gripper, and MoveIt 2.

{bdg-info}`5-DOF Arm` {bdg-info}`Cycloidal 20:1` {bdg-info}`MoveIt 2`
:::

:::{grid-item-card} Perception
:link: perception/index
:link-type: doc

**3D Vision & 6-DOF Pose Estimation**

RGB-D point cloud processing, YOLO oriented bounding box (OBB) tracking, RANSAC plane filtering, and multi-frame averaged grasp/place estimation.

{bdg-info}`YOLOv8 OBB` {bdg-info}`PCL` {bdg-info}`RGB-D`
:::

:::{grid-item-card} Autonomy
:link: autonomy/index
:link-type: doc

**Mission Planning & Order Execution**

Referee box communication, Unified Planning (`pyperplan` / `fast-downward`) for produce and recycle orders, station management, and execution coordination.

{bdg-info}`Unified Planning` {bdg-info}`PDDL` {bdg-info}`SML RefBox`
:::

::::

---

## RoboCup Smart Manufacturing League (SML)

```{raw} html
<div class="sml-showcase">
  <div>
    <h3 style="margin-top: 0;">About the 2026 Smart Manufacturing League</h3>
    <p>
      Launched in 2026 under <strong>RoboCup Industrial</strong>, the <strong>Smart Manufacturing League (SML)</strong>
      unifies the former <em>RoboCup@Work</em> and <em>RoboCup Logistics League (RCLL)</em> into a single smart-factory
      benchmark combining intra-logistics, mobile manipulation, on-demand assembly (<em>Produce</em> orders), and disassembly (<em>Recycle</em> orders).
    </p>
    <p style="margin-bottom: 0.5rem;">
      KARMA operates across storage shelves, assembly workbenches, and customer counters under the
      <em>Embodied Autonomous Intelligence Workshop (EAI-WS)</em> transition-year competition framework.
    </p>
    <div class="sml-links">
      <a class="sml-link-btn" href="https://github.com/robocup-sml/sml-embodied-autonomous-intelligence" target="_blank" rel="noopener">EAI-WS Competition Concept ↗</a>
      <a class="sml-link-btn" href="https://github.com/robocup-sml/transition_year_rules" target="_blank" rel="noopener">SML 2026 Transition Rules ↗</a>
      <a class="sml-link-btn" href="https://github.com/robocup-sml/sml_messages" target="_blank" rel="noopener">SML ROS 2 Messages ↗</a>
      <a class="sml-link-btn" href="https://www.robocup.org/leagues/36" target="_blank" rel="noopener">RoboCup SML Portal ↗</a>
    </div>
  </div>
  <div class="sml-showcase-media">
    <img src="_static/sml_overview.png" alt="RoboCup SML Embodied Autonomous Intelligence Workshop smart factory overview" />
  </div>
</div>
```

---

## Platform Technical Specifications

| System Domain | Component / Parameter | Specification / Technology |
| :--- | :--- | :--- |
| **Locomotion** | Drive Kinematics | 4-wheel independent Mecanum omnidirectional drive |
| **Localization** | Planar Tracking | 3-wheel ground-sprung dead-wheel pods + BNO085 IMU + Optical Flow |
| **Manipulator** | Degrees of Freedom | 5-DOF (Yaw-Pitch-Pitch-Pitch-Roll) + Conformal Parallel Gripper |
| **Actuation** | Joint Actuators | NEMA23 Steppers, BLDC motors with cycloidal gearboxes, Dynamixel servos |
| **Primary Compute** | Companion Computer | NVIDIA Jetson AGX Orin (Ubuntu 22.04 LTS, ROS 2 Humble) |
| **Real-Time Control** | Embedded Microcontroller | Dual STM32F411CEU6 (ARM Cortex-M4F @ 96 MHz) running FreeRTOS |
| **Power System** | Supply Bus | 24.0 V Nominal battery pack with selective actuation kill switches |
| **Safety Architecture** | Hardware Watchdog | 150 ms communication deadman cutoff, emergency stop gating |

---

## System Architecture

```{mermaid}
flowchart TD
    subgraph Ref_Layer ["Referee System"]
        Ref["Referee Order Server"] -->|Task Orders| GP["Global Task Planner: UP"]
    end

    subgraph High_Level ["NVIDIA Jetson AGX Orin (ROS 2 Humble)"]
        GP -->|Planned Tasks| Exec["Task Executor"]
        Exec -->|Perception Request| PCL["PCL 3D Perception Pipeline"]
        Exec -->|Arm Commands| MTC["MoveIt 2 Manipulation Planner"]
        Exec -->|Velocity Commands| NAV["Nav2 Mobile Base Navigation"]
    end

    subgraph Low_Level ["Real-Time Embedded Firmware (STM32F411)"]
        NAV -.->|Twist Velocity| FreeRTOS["Base Motion Controller"]
        MTC -.->|Joint Targets| ArmPCB["Joint Controller PCBs"]
        FreeRTOS -->|20 kHz PWM| Motors["Drive Motors & Encoders"]
        Sensors["3x Deadwheels & BNO085 IMU"] -->|50 Hz Telemetry| FreeRTOS
        FreeRTOS -->|Odom & IMU Telemetry| NAV
    end
```

```{toctree}
:maxdepth: 2
:caption: Robot Subsystems
:hidden:

mobile_base/index
manipulator/index
perception/index
autonomy/index
```
