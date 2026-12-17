cmake_minimum_required(VERSION 3.8)
project(house_simulation)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch worlds models config maps
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/generate_map_from_sdf.py scripts/add_random_obstacles.py scripts/eval_moving_obstacles.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()