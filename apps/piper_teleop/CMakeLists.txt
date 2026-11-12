cmake_minimum_required(VERSION 3.10)
project(piper_teleop)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(piper_cpp REQUIRED)

# 算法层保持独立：不依赖 KDL、ROS 或 piper_cpp。这样可以用模拟动力学模型做纯单元
# 测试，也方便以后替换为 Pinocchio 或其他动力学后端。
add_library(piper_gravity_compensation_algorithm STATIC
  src/algorithm/gravity_compensation/gravity_compensator.cpp
)
target_include_directories(piper_gravity_compensation_algorithm
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_compile_features(piper_gravity_compensation_algorithm PUBLIC cxx_std_17)

# 遥操作相关算法保持无硬件依赖：相对关节映射和从臂外力估计可独立进行纯单元测试。
add_library(piper_teleop_control_algorithm STATIC
  src/algorithm/motion_mapping/joint_motion_mapper.cpp
  src/algorithm/force_feedback/force_feedback_estimator.cpp
  src/algorithm/force_feedback/tracking_force_feedback.cpp
  src/algorithm/gripper_control/gripper_follower.cpp
  src/algorithm/gripper_control/gripper_haptic_feedback.cpp
)
target_link_libraries(piper_teleop_control_algorithm
  PUBLIC piper_gravity_compensation_algorithm
)

# 基础设施层将官方 URDF 转换为 KDL 动力学模型。
add_library(piper_gravity_compensation_kdl STATIC
  src/infrastructure/dynamics/kdl_gravity_model.cpp
)
target_link_libraries(piper_gravity_compensation_kdl
  PUBLIC
    piper_gravity_compensation_algorithm
    Eigen3::Eigen
  PRIVATE
    kdl_parser::kdl_parser
    ${orocos_kdl_LIBRARIES}
)

# 应用层负责“读取反馈 -> 计算重力矩 -> 通过现有 PiperInterfaceV2 下发”。
add_library(piper_teleop_logging STATIC
  src/infrastructure/logging/gravity_csv_logger.cpp
  src/infrastructure/logging/bilateral_teleop_csv_logger.cpp
)
target_link_libraries(piper_teleop_logging
  PUBLIC piper_gravity_compensation_algorithm
)

add_library(piper_gravity_compensation_application STATIC
  src/application/single_arm_gravity_compensation.cpp
)
target_link_libraries(piper_gravity_compensation_application
  PUBLIC
    piper_gravity_compensation_algorithm
    piper_teleop_logging
    piper_cpp::piper_cpp
)

add_library(piper_bilateral_teleoperation_application STATIC
  src/application/bilateral_arm_teleoperation.cpp
)
target_link_libraries(piper_bilateral_teleoperation_application
  PUBLIC
    piper_gravity_compensation_algorithm
    piper_teleop_control_algorithm
    piper_teleop_logging
    piper_cpp::piper_cpp
)

add_executable(piper_gravity_compensation src/main.cpp)
target_link_libraries(piper_gravity_compensation
  PRIVATE
    piper_gravity_compensation_application
    piper_gravity_compensation_kdl
    ament_index_cpp::ament_index_cpp
)

add_executable(piper_bilateral_teleop src/bilateral_main.cpp)
target_link_libraries(piper_bilateral_teleop
  PRIVATE
    piper_bilateral_teleoperation_application
    piper_gravity_compensation_kdl
    ament_index_cpp::ament_index_cpp
)

install(
  TARGETS
    piper_gravity_compensation_algorithm
    piper_teleop_control_algorithm
    piper_gravity_compensation_kdl
    piper_teleop_logging
    piper_gravity_compensation_application
    piper_bilateral_teleoperation_application
    piper_gravity_compensation
    piper_bilateral_teleop
  EXPORT piper_teleop_targets
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(piper_teleop_targets HAS_LIBRARY_TARGET)
ament_export_dependencies(
  ament_index_cpp
  Eigen3
  kdl_parser
  orocos_kdl
  piper_cpp
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_gravity_compensator
    test/algorithm/gravity_compensation/gravity_compensator_test.cpp
  )
  target_link_libraries(test_gravity_compensator
    piper_gravity_compensation_algorithm
  )

  ament_add_gtest(test_kdl_gravity_model
    test/infrastructure/dynamics/kdl_gravity_model_test.cpp
  )
  target_link_libraries(test_kdl_gravity_model
    piper_gravity_compensation_kdl
    ament_index_cpp::ament_index_cpp
  )

  ament_add_gtest(test_joint_motion_mapper
    test/algorithm/motion_mapping/joint_motion_mapper_test.cpp
  )
  target_link_libraries(test_joint_motion_mapper
    piper_teleop_control_algorithm
  )

  ament_add_gtest(test_force_feedback_estimator
    test/algorithm/force_feedback/force_feedback_estimator_test.cpp
  )
  target_link_libraries(test_force_feedback_estimator
    piper_teleop_control_algorithm
  )

  ament_add_gtest(test_tracking_force_feedback
    test/algorithm/force_feedback/tracking_force_feedback_test.cpp
  )
  target_link_libraries(test_tracking_force_feedback
    piper_teleop_control_algorithm
  )

  ament_add_gtest(test_gripper_follower
    test/algorithm/gripper_control/gripper_follower_test.cpp
  )
  target_link_libraries(test_gripper_follower
    piper_teleop_control_algorithm
  )

  ament_add_gtest(test_gripper_haptic_feedback
    test/algorithm/gripper_control/gripper_haptic_feedback_test.cpp
  )
  target_link_libraries(test_gripper_haptic_feedback
    piper_teleop_control_algorithm
  )
endif()

ament_package()
