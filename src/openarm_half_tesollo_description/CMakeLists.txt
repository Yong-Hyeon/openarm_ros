cmake_minimum_required(VERSION 3.8)
project(openarm_half_tesollo_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch rviz urdf meshes
  DESTINATION share/${PROJECT_NAME})

ament_package()
