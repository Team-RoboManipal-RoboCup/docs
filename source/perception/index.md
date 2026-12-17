# Perception

The perception pipeline provides 3D spatial awareness, object recognition, and 6-DOF pose estimation for RoboCup Smart Manufacturing League (SML) manipulation tasks.

By fusing deep learning (YOLO oriented bounding boxes) with 3D point clouds from RGB-D cameras using the Point Cloud Library (PCL), the perception pipeline identifies raw materials, assembly parts, and workstation planes. It delivers filtered, temporally averaged 6D grasp and place targets directly to the MoveIt 2 motion planning system.

---

## Visual Overview

```{figure} assets/pose_estimation.jpeg
:alt: 6-DOF brick pose estimation using RGB-D and YOLO OBB fusion
:width: 75%

Real-time RGB-D point cloud segmentation and 6-DOF brick pose estimation for autonomous grasping.
```

---

## Perception Modules

::::{grid} 1 1 2 2
:gutter: 3

:::{grid-item-card} Object Detection & Pose Estimation (PCL)
:link: object_detection
:link-type: doc

**YOLO OBB + Point Cloud Pipeline**

Full breakdown of `inference_node`, `pcl_geometry_node`, `perception_server`, RANSAC plane removal, Euclidean clustering, hybrid orientation estimation, and multi-frame averaging.

{bdg-primary}`YOLOv8 OBB` {bdg-primary}`PCL` {bdg-secondary}`ROS 2 Services`
:::

:::{grid-item-card} Pipeline Operating Modes
:class-card: sd-border-1

**Pick & Place Target Generation**

- **Pick Mode** (`/perception/get_averaged_pose`): Multi-frame consistent 6-DOF brick poses, class IDs, and OBB dimensions.
- **Place Mode** (`/perception/get_averaged_place_pose`): Collision-safe drop-off pose distribution across workbench bounds.
:::

::::

```{toctree}
:maxdepth: 2
:caption: Perception Modules
:hidden:

object_detection
```
