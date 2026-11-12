cmake_minimum_required(VERSION 3.10)
project(piper_cpp_moveit)

find_package(ament_cmake REQUIRED)

# 本包仅包含配置和 launch 资源，不编译任何库。
install(DIRECTORY config launch srdf rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
