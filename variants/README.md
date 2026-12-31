# Preserved implementation variants

The default RViz workflow uses the bundled `nav6d/` planner and `nav6d_sim/` Python package described in the [main README](../README.md).

The implementations below retain the original source code unchanged. This directory has a `COLCON_IGNORE` marker because the alternatives declare the same ROS 2 package names as the default packages.

| Variant | Original path | ROS 2 package |
| --- | --- | --- |
| [nav6dd](nav6dd/) | `nav6dd/` | `nav6d` |
| [nav6d_node](nav6d_node/) | `nav6d_node/` | `nav6d_sim` |
| [standalone](standalone/) | `nav_6d_optimize_traj.py` at repository root | Standalone duplicate script |

The `nav6d_node` variant has experimental Vicon/MAVROS mission inputs, launch files and trajectory handover changes. Its original optimizer currently fails Python parsing (duplicate `if` statement at lines 134–135). It is preserved for follow-up work and is not the default executable. See its [runbook](nav6d_node/REAL_WORLD_RUN_COMMANDS.md).

To work with a variant, use an independent ROS 2 workspace containing only the selected implementation of each package. Copy the chosen package folder without this parent `COLCON_IGNORE` marker. Do not build both variants of the same package together. Resolve and validate existing code issues before using the experimental stack.
