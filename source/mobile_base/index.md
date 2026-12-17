# Mobile Base

The mobile base platform provides omnidirectional mobility, localization, power distribution, and real-time drive control for RoboManipal's RoboCup Smart Manufacturing League (SML) robot.

The platform utilizes a 4-wheel Mecanum drive in an X-configuration, supported by spring-loaded dead-wheel odometry pods, an optical flow ground velocity sensor, a high-current power distribution PCB, and embedded motor controllers running FreeRTOS.

---

## Mechanical & Tracking Hardware

::::{grid} 1 1 3 3
:gutter: 3

:::{grid-item-card} Mecanum Drivetrain
:link: drivetrain
:link-type: doc

**4-Wheel Holonomic X-Drive**

24V Rhino IG52 planetary motors, 152 mm Mecanum rollers, machined aluminium couplers, and inverse kinematic twist mapping.
:::

:::{grid-item-card} Dead-Wheel Odometry Pods
:link: odometry_pods
:link-type: doc

**Spring-Loaded Tracking Pods**

3-wheel ground-sprung dead-wheel suspension decoupled from drive slip, maintaining continuous floor contact.
:::

:::{grid-item-card} Optical Flow Sensor
:link: optical_flow
:link-type: doc

**Non-Contact Ground Velocity**

Underside optical flow sensing module providing redundant 2D planar velocity tracking across arena surfaces.
:::

::::

---

## Electronics & Embedded Control

::::{grid} 1 1 3 3
:gutter: 3

:::{grid-item-card} Power Distribution Board
:link: power_distribution
:link-type: doc

**24 V Bus & Hardware Protection**

Centralized high-current power routing, selective actuation kill switches, polyfuse/TVS protection, and safety gating.
:::

:::{grid-item-card} Drive Motors & Embedded Control
:link: motor_control
:link-type: doc

**FreeRTOS Motor Firmware**

STM32F411 low-level motor driver control, 20 kHz PWM generation, encoder feedback loops, and 150 ms deadman watchdog.
:::

:::{grid-item-card} Sensor Fusion (Dead-Wheels & IMU)
:link: sensor_fusion
:link-type: doc

**Embedded State Estimation**

Fuses 3-deadwheel encoders with BNO085 IMU telemetry for drift-resistant planar odometry streaming.
:::

::::

---

## Localization & Navigation Stack

::::{grid} 1 1 2 2
:gutter: 3

:::{grid-item-card} Navigation Stack Overview
:link: navigation/index
:link-type: doc

**End-to-End Autonomous Navigation**

Gazebo/RViz SLAM demonstration, full ROS 2 navigation architecture diagram, and module breakdown.
:::

:::{grid-item-card} Dead-Wheel Odometry & Serial Bridge
:link: navigation/odometry
:link-type: doc

**UART Framing & TF Broadcasting**

STM32 serial bridge node, `smart_brain` kinematic integration, and `odom → base_link` transform publishing.
:::

:::{grid-item-card} SLAM & Nav2 Motion Planning
:link: navigation/slam_localization
:link-type: doc

**Mapping, AMCL & MPPI Control**

SLAM Toolbox occupancy mapping, AMCL omnidirectional localization, SmacPlanner2D, MPPI critics, and layered costmaps.
:::

:::{grid-item-card} Workstation & Shelf Alignment
:link: navigation/shelf_alignment
:link-type: doc

**Sub-Centimeter LiDAR Docking**

Split-and-merge `laser_line_extraction` segmentation and closed-loop shelf docking controller (`align.py`).
:::

::::

```{toctree}
:maxdepth: 2
:caption: Mechanical & Tracking
:hidden:

drivetrain
odometry_pods
optical_flow
```

```{toctree}
:maxdepth: 2
:caption: Electronics & Embedded Control
:hidden:

power_distribution
motor_control
sensor_fusion
```

```{toctree}
:maxdepth: 2
:caption: Navigation & Localization
:hidden:

navigation/index
```
