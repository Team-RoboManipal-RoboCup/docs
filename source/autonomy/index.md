# Autonomy

The autonomy system provides high-level mission management, referee box communication, and task planning for RoboCup Smart Manufacturing League (SML) competitions.

Operating above the navigation and manipulation layers, the global task planner translates competition orders (produce and recycle) into ordered action sequences using classical automated planning frameworks.

---

## Autonomy Modules

::::{grid} 1 1 2 2
:gutter: 3

:::{grid-item-card} Task Planning & Execution
:link: task_planning
:link-type: doc

**Unified Planning & Order Executor**

Consumes `sml_messages/Task` orders from the referee server, synthesizes grounded `PlannedTask` sequences via `pyperplan` / `fast-downward`, and coordinates Nav2 + MoveIt 2 + Perception.

{bdg-primary}`Unified Planning` {bdg-primary}`PDDL` {bdg-secondary}`ROS 2 Humble`
:::

:::{grid-item-card} Supported SML Order Workflows
:class-card: sd-border-1

**Competition Mission Modes**

- **Produce Orders (`OT_PRODUCE`)**: Fetch raw blocks from storage shelves → assemble at workbench → deliver finished product to customer counter.
- **Recycle Orders (`OT_RECYCLE`)**: Collect assembled product from counter → return to workbench for disassembly → restock blocks onto storage shelves.
:::

::::

```{toctree}
:maxdepth: 2
:caption: Autonomy Modules
:hidden:

task_planning
```
