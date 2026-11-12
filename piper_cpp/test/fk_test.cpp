#include "piper_cpp/fk.h"

#include <gtest/gtest.h>

using piper_cpp::PiperForwardKinematics;

// 厂商 SDK 给出了默认（带偏移）DH 参数组在零关节角时的 home 位姿，单位为 mm 和度；
// 正运动学必须在零关节角处复现该位姿，从而锁定输出单位。非偏移参数组给出的位姿只精确到
// 毫米，因此不对其做断言。
// 验证正运动学输出单位，并将零位姿与厂商 DH 模型进行对比。
TEST(ForwardKinematics, ZeroJointsGiveTheHomePoseInMillimetresAndDegrees)
{
    PiperForwardKinematics fk;
    const auto pose = fk.calcFK({0, 0, 0, 0, 0, 0}).back();
    for (int i = 0; i < 6; ++i)
        EXPECT_NEAR(pose[i], fk.init_pos[i], 0.001) << "component " << i;
}

// 验证关节输入按弧度解释，而不是按角度解释。
TEST(ForwardKinematics, InputIsRadians)
{
    PiperForwardKinematics fk;
    // 关节 1 旋转四分之一圈后，home 位置会从 +x 方向转到 +y 方向。
    const auto pose = fk.calcFK({PiperForwardKinematics::PI / 2, 0, 0, 0, 0, 0}).back();
    EXPECT_NEAR(pose[0], 0.0, 0.01);
    EXPECT_NEAR(pose[1], fk.init_pos[0], 0.01);
    EXPECT_NEAR(pose[2], fk.init_pos[2], 0.01);
}
