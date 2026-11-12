find_package(GTest REQUIRED)
include(GoogleTest)

# 关闭流程若出现回归，会表现为测试挂起，因此为每个测试设置超时上限。GTest::Main 是
# 本项目支持的每个 CMake 版本中 FindGTest 提供的目标；较新的 gtest_main 目标到 3.20 才出现。
#
# 辅助函数：注册一个测试可执行文件，链接 SDK，并自动发现其中的 GTest 用例。
function(add_piper_test name)
    add_executable(${name} ${name}.cpp)
    target_link_libraries(${name} PRIVATE piper_cpp GTest::Main)
    gtest_discover_tests(${name} PROPERTIES TIMEOUT 30)
endfunction()

add_piper_test(std_can_interface_test)
add_piper_test(piper_interface_v2_test)
add_piper_test(piper_parser_v2_test)
add_piper_test(timed_freq_state_test)
add_piper_test(fk_test)
