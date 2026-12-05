cmake_minimum_required(VERSION 3.8)
project(projeto_bloco_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz urdf worlds models
  DESTINATION share/${PROJECT_NAME})

ament_package()
