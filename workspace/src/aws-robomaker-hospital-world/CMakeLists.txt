cmake_minimum_required(VERSION 3.16)
project(aws_robomaker_hospital_world)

find_package(ament_cmake REQUIRED)

# The worlds only use models shipped in models/ and ignition_models/, so nothing
# has to be downloaded at build time. fuel_utility.py / setup.sh remain for
# fetching extra Fuel models by hand.
install(DIRECTORY launch models ignition_models photos worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")

ament_package()
