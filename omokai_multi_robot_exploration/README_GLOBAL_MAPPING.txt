OMOKAI THREE-ROBOT GLOBAL OCCUPANCY MAPPING

This replacement removes:
- three SLAM Toolbox nodes
- multirobot_map_merge
- local map frames and map-to-map merging

It adds:
- one fixed 30 m x 30 m OccupancyGrid
- all three filtered LaserScan streams ray-traced into /global_map
- static known-pose map->odom transforms
- the existing centralized information-gain frontier coordinator

Launch:
  ros2 launch omokai_multi_robot_exploration \
    multirobot_bookstore_global_mapping.launch.py

RViz:
  Fixed Frame: map
  Map Topic: /global_map
  Update Topic: empty

Save:
  ros2 run nav2_map_server map_saver_cli \
    -f ~/omokai_ws/maps/bookstore_global \
    --ros-args -r map:=/global_map
