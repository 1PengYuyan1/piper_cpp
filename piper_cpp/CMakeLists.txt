cmake_minimum_required(VERSION 3.10)
project(piper_cpp VERSION 1.0 LANGUAGES CXX)

# 公共头文件依赖 C++17 语言特性。
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 通过 pkg-config 查找 libsocketcan。
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBCANSOCKET REQUIRED libsocketcan)

# 库目标。
add_library(piper_cpp STATIC
    src/can_utils.cpp
    src/types/core.cpp
    src/protocol/piper_parser_v2.cpp
    src/interface/piper_interface_v2.cpp
)
# 虽然构建为静态库，但需要能够链接进共享库（例如 ROS 插件）。
set_target_properties(piper_cpp PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(piper_cpp
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE ${LIBCANSOCKET_INCLUDE_DIRS}
)

target_link_libraries(piper_cpp
    PUBLIC ${LIBCANSOCKET_LIBRARIES}
)

# 创建一个 SDK 示例/测试可执行文件，并自动应用库的头文件路径和链接依赖。
function(add_piper_executable exe_name src_file)
    add_executable(${exe_name} scripts/${src_file})
    target_link_libraries(${exe_name} PRIVATE piper_cpp)
    target_include_directories(${exe_name} PRIVATE include)
endfunction()

# 命令行工具与硬件冒烟测试。每个源文件头部都包含使用说明；
# 全部安装后，用户无需源码目录即可直接运行这些工具。
add_piper_executable(piper_cpp_can_utils_demo can_utils_demo.cpp)
add_piper_executable(piper_cpp_std_can_interface_read std_can_interface_read_test.cpp)
add_piper_executable(piper_parser_v2_read_test piper_parser_v2_read_test.cpp)
add_piper_executable(piper_interface_v2_read_test piper_interface_v2_read_test.cpp)
add_piper_executable(can_activate can_activate.cpp)
add_piper_executable(piper_enable piper_enable.cpp)
add_piper_executable(piper_gripper_sweep piper_gripper_sweep.cpp)
add_piper_executable(piper_joint_ctrl_demo piper_joint_ctrl_demo.cpp)
add_piper_executable(piper_joint_sine_demo piper_joint_sine_demo.cpp)
add_piper_executable(piper_end_pose_demo piper_end_pose_demo.cpp)
add_piper_executable(piper_go_zero piper_go_zero.cpp)
add_piper_executable(piper_set_zero piper_set_zero.cpp)
add_piper_executable(piper_set_role piper_set_role.cpp)
add_piper_executable(piper_read_firmware piper_read_firmware.cpp)
add_piper_executable(piper_reset piper_reset.cpp)

option(BUILD_TESTING "Build the unit tests (requires GTest)" ON)
if(BUILD_TESTING)
    enable_testing()
    add_subdirectory(test)
endif()

# 安装可供下游使用的 CMake 包配置，使外部目标能够链接 piper_cpp::piper_cpp。
include(GNUInstallDirs)
install(TARGETS piper_cpp
    EXPORT piper_cppTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(TARGETS piper_cpp_can_utils_demo
        piper_cpp_std_can_interface_read
        piper_parser_v2_read_test
        piper_interface_v2_read_test
        can_activate
        piper_enable
        piper_gripper_sweep
        piper_joint_ctrl_demo
        piper_joint_sine_demo
        piper_end_pose_demo
        piper_go_zero
        piper_set_zero
        piper_set_role
        piper_read_firmware
        piper_reset
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

install(EXPORT piper_cppTargets
    FILE piper_cppTargets.cmake
    NAMESPACE piper_cpp::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/piper_cpp
)

include(CMakePackageConfigHelpers)
configure_package_config_file(
    cmake/piper_cppConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/piper_cppConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/piper_cpp
)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/piper_cppConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/piper_cppConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/piper_cppConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/piper_cpp
)
