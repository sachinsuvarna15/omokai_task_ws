# Omokai C++ Replaceable-Layer Fuser

This node publishes `/global_map` by rebuilding a fixed 600 x 600 canvas from
the latest local SLAM Toolbox maps:

- `/robot_1/map`
- `/omokai_tb3_rgbd1/map`
- `/omokai_tb3_rgbd2/map`

Each new local map replaces the previous layer for that robot. Historical laser
cells are never accumulated permanently. When the SLAM safety supervisor or a
manual test publishes a quarantine event, that robot's entire layer is removed.
After release, a fresh local map is required before the layer is admitted again.

Interfaces retained from the old mapper:

- map: `/global_map`
- metadata: `/global_map_metadata`
- status: `/global_mapping/status`
- reset: `/global_mapping/reset`
- quarantine: `/multi_robot_exploration/slam_quarantine`
