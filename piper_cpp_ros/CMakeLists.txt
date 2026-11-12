cmake_minimum_required(VERSION 3.10)
project(piper_cpp_ros)

if(NOT CMAKE_CXX_STANDARD)
  # 如果父工作区已设置 C++ 标准，则沿用该设置。
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  # 在常见 ROS 2 构建选项下保持硬件接口编译无警告。
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(piper_cpp REQUIRED)

# ros2_control 以插件形式加载本组件，因此必须构建为共享库。
add_library(piper_cpp_ros SHARED
  src/piper_hardware_interface.cpp
)
target_compile_features(piper_cpp_ros PUBLIC cxx_std_17)
target_include_directories(piper_cpp_ros PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(piper_cpp_ros
  rclcpp
  rclcpp_lifecycle
  hardware_interface
  pluginlib
)
target_link_libraries(piper_cpp_ros piper_cpp::piper_cpp)

# 在 pluginlib 的 hardware_interface 插件索引中注册 PiperHardware。
pluginlib_export_plugin_description_file(hardware_interface piper_cpp_ros.xml)

# 安装库文件以及 launch 文件运行所需的全部资源。
install(TARGETS piper_cpp_ros
  EXPORT export_piper_cpp_ros
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # 纯单位转换测试，不依赖 CAN 设备或正在运行的控制器管理器。
  ament_add_gtest(command_conversion_test test/command_conversion_test.cpp)
  target_include_directories(command_conversion_test PRIVATE include)
endif()

ament_export_targets(export_piper_cpp_ros HAS_LIBRARY_TARGET)
# 向下游 ament 包导出传递依赖。
ament_export_dependencies(rclcpp rclcpp_lifecycle hardware_interface pluginlib piper_cpp)

ament_package()
