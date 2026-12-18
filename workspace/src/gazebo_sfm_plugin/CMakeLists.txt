cmake_minimum_required(VERSION 3.16)
project(gazebo_sfm_plugin)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)

# Header-only; install it with `make install` in src/lightsfm
find_path(LIGHTSFM_INCLUDE_DIR lightsfm/sfm.hpp REQUIRED)

set(PLUGINS
  PedestrianSFMPlugin
  ActorStatePublisherPlugin
  ActorVelocitySubscriberPlugin
  ModelStatePublisherPlugin
)

foreach(plugin ${PLUGINS})
  add_library(${plugin} SHARED src/${plugin}.cpp)
  target_include_directories(${plugin} PRIVATE include)
  target_include_directories(${plugin} SYSTEM PRIVATE ${LIGHTSFM_INCLUDE_DIR})
  target_link_libraries(${plugin}
    rclcpp::rclcpp
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    gz-plugin::register
    gz-sim::gz-sim
  )
endforeach()

install(TARGETS ${PLUGINS}
  LIBRARY DESTINATION lib
)
install(DIRECTORY launch worlds media/models
  DESTINATION share/${PROJECT_NAME}
)

# Let Gazebo find the plugins and the actor meshes once the workspace is sourced
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/gazebo_sfm_plugin.dsv.in")

ament_package()
