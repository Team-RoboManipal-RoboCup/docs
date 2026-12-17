# KARMA — RoboCup SML 2026

```{raw} html
<p class="karma-intro-lead">
  Technical documentation for <strong>KARMA</strong>, Team RoboManipal's autonomous mobile manipulation platform
  engineered for the <strong>RoboCup Smart Manufacturing League (SML) 2026</strong>.
</p>
<figure class="karma-showcase-figure">
  <img src="_static/karma_hero.png" alt="KARMA autonomous mobile manipulator built by Team RoboManipal" />
  <figcaption class="karma-figure-caption">
    KARMA: 4-wheel Mecanum chassis, 5-DOF carbon-fiber manipulator arm, and overhead RGB-D camera mast.
  </figcaption>
</figure>
```

---

## Core Subsystems

::::{grid} 1 1 2 2
:gutter: 3

:::{grid-item-card} Mobile Base
:link: mobile_base/index
:link-type: doc

4-wheel independent Mecanum chassis, spring-loaded dead-wheel odometry pods, optical flow sensor, 24 V power distribution PCB, FreeRTOS motor firmware, and Nav2/SLAM navigation.
:::

:::{grid-item-card} Manipulator
:link: manipulator/index
:link-type: doc

5-DOF articulated arm kinematics and dynamics, 20:1 cycloidal gearboxes, carbon-fiber composite links, solenoid joint braking, distributed joint PCBs, parallel gripper, MoveIt 2, and AgileX Piper workbench arm.
:::

:::{grid-item-card} Perception
:link: perception/index
:link-type: doc

Real-time RGB-D point cloud pipeline fusing YOLOv8 oriented bounding box tracking with PCL RANSAC plane removal, Euclidean clustering, and multi-frame averaged 6-DOF grasp/place poses.
:::

:::{grid-item-card} Autonomy
:link: autonomy/index
:link-type: doc

Referee box integration, Unified Planning (`pyperplan` / `fast-downward`) task synthesis for produce and recycle orders, station sequencing, and warehouse execution.
:::

::::

---

## RoboCup Smart Manufacturing League (SML)

```{raw} html
<div class="sml-split">
  <div>
    <p>
      Introduced in 2026 under <strong>RoboCup Industrial</strong>, the <strong>Smart Manufacturing League (SML)</strong>
      merges the former <em>RoboCup@Work</em> and <em>RoboCup Logistics League (RCLL)</em> into a unified smart-factory benchmark.
      Robots autonomously manage warehouse inventory, handle parts across storage shelves and workbenches, and fulfill
      <strong>Produce</strong> (assembly) and <strong>Recycle</strong> (disassembly) orders under the
      <em>Embodied Autonomous Intelligence Workshop (EAI-WS)</em> transition-year framework.
    </p>
    <ul>
      <li><a href="https://github.com/robocup-sml/sml-embodied-autonomous-intelligence" target="_blank" rel="noopener">Official EAI-WS Competition Concept (GitHub)</a></li>
      <li><a href="https://github.com/robocup-sml/transition_year_rules" target="_blank" rel="noopener">SML 2026 Transition Year Rules (GitHub)</a></li>
      <li><a href="https://github.com/robocup-sml/sml_messages" target="_blank" rel="noopener">SML ROS 2 Message Definitions (sml_messages)</a></li>
      <li><a href="https://www.robocup.org/leagues/36" target="_blank" rel="noopener">RoboCup Federation — Smart Manufacturing League</a></li>
    </ul>
  </div>
  <figure class="karma-figure-frame">
    <img src="_static/sml_arena.png" alt="RoboCup Industrial smart manufacturing competition arena with mobile robots and workstations" />
    <figcaption class="karma-figure-caption">
      RoboCup Industrial competition arena with autonomous mobile robots operating across factory workstations.
    </figcaption>
  </figure>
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
