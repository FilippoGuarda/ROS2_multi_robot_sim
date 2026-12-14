cmake_minimum_required(VERSION 3.16)
project(multi_robot_sim)

find_package(ament_cmake REQUIRED)

# this needed to tell colcon to place launch files in the share folder
install(DIRECTORY launch scripts worlds config urdf meshes
  DESTINATION share/${PROJECT_NAME}
  PATTERN "*:Zone.Identifier" EXCLUDE
  PATTERN "__pycache__" EXCLUDE
)

install(PROGRAMS
  scripts/moving_obstacle_spawner.py
  scripts/moving_obstacle_patrol.py
  scripts/moving_actor_patrol.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
