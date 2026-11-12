#include "piper_cpp/interface/piper_interface_v2.h"
#include "piper_cpp/protocol/piper_parser_v2.h"
#include <cmath>
#include <cstring>

namespace piper_cpp
{

/// 协议中 0.001° 单位到弧度的换算系数。
static constexpr double MILLIDEG2RAD = 0.001 * M_PI / 180;

/// 构造基于 CAN 的接口，并按消息部分数量初始化各反馈缓存。
PiperInterfaceV2::PiperInterfaceV2(
    std::string can_name, bool judge_flag, bool auto_init, bool dh_offset, bool sdk_joint_limit, bool sdk_gripper_limit
)
    : can_name_(std::move(can_name)), sdk_joint_limit_(sdk_joint_limit), sdk_gripper_limit_(sdk_gripper_limit)
{
    // 在此初始化解析器及其他成员。
    parser_ = std::make_unique<PiperParserV2>();
    parser_->setFirmwareProtocol(firmware_protocol_);
    fk_ = std::make_unique<PiperForwardKinematics>(dh_offset);
    arm_can_ = std::make_unique<StdCanInterface>(
        can_name_, 1000000, judge_flag, auto_init,
        [this](const struct can_frame &frame, double timestamp) { parseCANFrame(frame, timestamp); }
    );

    arm_status_.setNumCallers(1);
    arm_end_pose_.setNumCallers(3);     // 末端位姿由 3 个部分更新。
    arm_joint_states_.setNumCallers(3); // 关节状态由 3 个部分更新。
    arm_gripper_msgs_.setNumCallers(1);
    arm_high_spd_fb_.setNumCallers(6); // 高速反馈来自 6 个关节。
    arm_low_spd_fb_.setNumCallers(6);  // 低速反馈来自 6 个关节。
    arm_current_end_vel_acc_.setNumCallers(1);
    arm_crash_protection_rating_fb_.setNumCallers(1);
    arm_gripper_teaching_pendant_fb_.setNumCallers(1);
    arm_current_motor_angle_limit_max_spd_.setNumCallers(1);
    arm_current_motor_max_acc_limit_.setNumCallers(1);
    arm_all_motor_angle_limit_max_spd_.setNumCallers(6); // 每个电机一条响应。
    arm_all_motor_max_acc_limit_.setNumCallers(6);       // 每个电机一条响应。
    arm_joint_ctrl_msgs_.setNumCallers(3); // 关节控制消息由 3 个部分更新。
    arm_gripper_ctrl_.setNumCallers(1);    // 夹爪控制消息。
    arm_motion_ctrl_code_151_.setNumCallers(1);
    arm_instruction_response_.setNumCallers(1);

    // 查询响应和命令回显只到达一次，并非周期发送，因此其时间跨度无法反映链路状态；
    // 只有周期反馈流保留默认超时。
    arm_crash_protection_rating_fb_.setHealthTimeout(kNoHealthTimeout);
    arm_gripper_teaching_pendant_fb_.setHealthTimeout(kNoHealthTimeout);
    arm_current_motor_angle_limit_max_spd_.setHealthTimeout(kNoHealthTimeout);
    arm_current_motor_max_acc_limit_.setHealthTimeout(kNoHealthTimeout);
    arm_all_motor_angle_limit_max_spd_.setHealthTimeout(kNoHealthTimeout);
    arm_all_motor_max_acc_limit_.setHealthTimeout(kNoHealthTimeout);
    arm_joint_ctrl_msgs_.setHealthTimeout(kNoHealthTimeout);
    arm_gripper_ctrl_.setHealthTimeout(kNoHealthTimeout);
    arm_motion_ctrl_code_151_.setHealthTimeout(kNoHealthTimeout);
    arm_instruction_response_.setHealthTimeout(kNoHealthTimeout);

    /// 待办：按 Python 版本的做法初始化其他成员。
}

/// 基于调用方提供的传输对象构造，主要用于 socketpair 测试。
PiperInterfaceV2::PiperInterfaceV2(
    std::unique_ptr<StdCanInterface> can, bool dh_offset, bool sdk_joint_limit, bool sdk_gripper_limit
)
    : PiperInterfaceV2("", /*judge_flag=*/false, /*auto_init=*/false, dh_offset, sdk_joint_limit, sdk_gripper_limit)
{
    arm_can_ = std::move(can);
    arm_can_->setCallback([this](const struct can_frame &frame, double timestamp) { parseCANFrame(frame, timestamp); });
}

/// 停止接收线程并释放所有缓存状态。
PiperInterfaceV2::~PiperInterfaceV2() { disconnectPort(); }

/// 打开传输层，可选启动接收线程，并发送启动查询命令。
bool PiperInterfaceV2::connectPort(bool can_init, bool piper_init, bool start_threads)
{
    if (connected_.load(std::memory_order_relaxed))
    {
        return true; // 已连接。
    }
    if (!arm_can_->init())
    {
        return false; // CAN 接口初始化失败。
    }
    connected_.store(true, std::memory_order_relaxed);
    if (can_init)
    {
        arm_can_->judgeCanInfo();
    }
    /// 待办：补充 piper_init 相关逻辑和线程。
    if (piper_init)
    {
        piperInit(); // 发送初始查询。
    }
    if (start_threads)
    {
        stop_read_.store(false, std::memory_order_relaxed);
        read_thread_ = std::thread(&PiperInterfaceV2::readLoop, this);
    }
    return true;
}

/// 发送一次性的电机限制查询和固件版本查询。
void PiperInterfaceV2::piperInit()
{
    // 发送关节限制、加速度限制和固件版本这三类“搜索”命令。
    /// 待办：实现实际要发送的命令。
    searchAllMotorLimits();
    sendFirmwareQuery();
}

/// 持续接收 CAN 帧，直到收到停止请求或套接字意外关闭。
void PiperInterfaceV2::readLoop()
{
    // readCanMessage() 会阻塞到有帧到达或 disconnectPort() 发出中断，因此无需休眠，
    // 队列中的帧会以解析速度尽快被取走。
    while (!stop_read_.load(std::memory_order_relaxed) && arm_can_->isOpen())
    {
        arm_can_->readCanMessage();
    }
    if (!stop_read_.load(std::memory_order_relaxed))
    {
        std::cerr << "Error: CAN socket closed unexpectedly; read thread stopped.\n";
    }
}

/// 停止接收线程、关闭套接字并清空所有缓存值。
/// @note `timeout` 仅为保持 API 兼容而保留，当前未使用。
void PiperInterfaceV2::disconnectPort(std::chrono::milliseconds timeout)
{
    if (!connected_.load(std::memory_order_relaxed))
    {
        return; // 已断开连接。
    }
    stop_read_.store(true, std::memory_order_relaxed);
    arm_can_->interruptRead();
    if (read_thread_.joinable())
    {
        read_thread_.join();
    }
    arm_can_->close();
    resetStates();
    connected_.store(false, std::memory_order_relaxed);
}

/// 清空所有反馈/回显缓存以及累计的固件数据。
void PiperInterfaceV2::resetStates()
{
    // 调用时接收线程已停止，因此这些状态不存在并发竞争。
    arm_status_.reset();
    arm_end_pose_.reset();
    arm_joint_states_.reset();
    arm_gripper_msgs_.reset();
    arm_high_spd_fb_.reset();
    arm_low_spd_fb_.reset();
    arm_current_end_vel_acc_.reset();
    arm_crash_protection_rating_fb_.reset();
    arm_gripper_teaching_pendant_fb_.reset();
    arm_current_motor_angle_limit_max_spd_.reset();
    arm_current_motor_max_acc_limit_.reset();
    arm_all_motor_angle_limit_max_spd_.reset();
    arm_all_motor_max_acc_limit_.reset();
    arm_joint_ctrl_msgs_.reset();
    arm_gripper_ctrl_.reset();
    arm_motion_ctrl_code_151_.reset();
    arm_instruction_response_.reset();
    arm_health_.reset();
    std::lock_guard<std::mutex> lk(firmware_data_mutex_);
    firmware_data_.clear();
}

/// 解码一个接收帧，并将数据写入对应缓存。
/// 格式错误或类型未知的帧会被忽略。
void PiperInterfaceV2::parseCANFrame(const struct can_frame &frame, double timestamp)
{
    // 使用解析器解析 CAN 帧。
    PiperMessage msg;
    if (parser_->decodeMessage(frame, timestamp, msg))
    {
        auto &pm = getParameterManager();
        auto health = arm_health_.getValue();
        switch (msg.type)
        {
        case ArmMsgType::StatusFeedback:
            arm_status_.set(msg.arm_status_msgs, msg.timestamp);
            health.arm_status = msg.arm_status_msgs;
            break;
        case ArmMsgType::EndPoseFeedback1:
        {
            auto latest_end_pose = arm_end_pose_.getValue();
            latest_end_pose.X_axis = msg.arm_end_pose.X_axis;
            latest_end_pose.Y_axis = msg.arm_end_pose.Y_axis;
            arm_end_pose_.set(latest_end_pose, msg.timestamp, 0);
            break;
        }
        case ArmMsgType::EndPoseFeedback2:
        {
            auto latest_end_pose = arm_end_pose_.getValue();
            latest_end_pose.Z_axis = msg.arm_end_pose.Z_axis;
            latest_end_pose.RX_axis = msg.arm_end_pose.RX_axis;
            arm_end_pose_.set(latest_end_pose, msg.timestamp, 1);
            break;
        }
        case ArmMsgType::EndPoseFeedback3:
        {
            auto latest_end_pose = arm_end_pose_.getValue();
            latest_end_pose.RY_axis = msg.arm_end_pose.RY_axis;
            latest_end_pose.RZ_axis = msg.arm_end_pose.RZ_axis;
            arm_end_pose_.set(latest_end_pose, msg.timestamp, 2);
            break;
        }
        case ArmMsgType::JointFeedback12:
        {
            auto joint_values = arm_joint_states_.getValue();
            if (sdk_joint_limit_)
            {
                joint_values.joint_1 =
                    pm.clampJointMilliDeg(PiperParamManager::Joint::J1, msg.arm_joint_feedback.joint_1);
                joint_values.joint_2 =
                    pm.clampJointMilliDeg(PiperParamManager::Joint::J2, msg.arm_joint_feedback.joint_2);
            }
            else
            {
                joint_values.joint_1 = msg.arm_joint_feedback.joint_1;
                joint_values.joint_2 = msg.arm_joint_feedback.joint_2;
            }
            arm_joint_states_.set(joint_values, msg.timestamp, 0);
            break;
        }
        case ArmMsgType::JointFeedback34:
        {
            auto joint_values = arm_joint_states_.getValue();
            if (sdk_joint_limit_)
            {
                joint_values.joint_3 =
                    pm.clampJointMilliDeg(PiperParamManager::Joint::J3, msg.arm_joint_feedback.joint_3);
                joint_values.joint_4 =
                    pm.clampJointMilliDeg(PiperParamManager::Joint::J4, msg.arm_joint_feedback.joint_4);
            }
            else
            {
                joint_values.joint_3 = msg.arm_joint_feedback.joint_3;
                joint_values.joint_4 = msg.arm_joint_feedback.joint_4;
            }
            arm_joint_states_.set(joint_values, msg.timestamp, 1);
            break;
        }
        case ArmMsgType::JointFeedback56:
        {
            auto joint_values = arm_joint_states_.getValue();
            if (sdk_joint_limit_)
            {
                joint_values.joint_5 =
                    pm.clampJointMilliDeg(PiperParamManager::Joint::J5, msg.arm_joint_feedback.joint_5);
                joint_values.joint_6 =
                    pm.clampJointMilliDeg(PiperParamManager::Joint::J6, msg.arm_joint_feedback.joint_6);
            }
            else
            {
                joint_values.joint_5 = msg.arm_joint_feedback.joint_5;
                joint_values.joint_6 = msg.arm_joint_feedback.joint_6;
            }
            arm_joint_states_.set(joint_values, msg.timestamp, 2);
            break;
        }
        case ArmMsgType::GripperFeedback:
        {
            // 更新夹爪消息。
            auto gripper_fb = msg.gripper_feedback;
            if (sdk_gripper_limit_)
            {
                gripper_fb.grippers_angle = pm.clampGripperMicrometers(gripper_fb.grippers_angle);
            }
            arm_gripper_msgs_.set(gripper_fb, msg.timestamp);
            break;
        }
        case ArmMsgType::HighSpdFeed1:
        case ArmMsgType::HighSpdFeed2:
        case ArmMsgType::HighSpdFeed3:
        case ArmMsgType::HighSpdFeed4:
        case ArmMsgType::HighSpdFeed5:
        case ArmMsgType::HighSpdFeed6:
        {
            // 更新各关节的高速反馈。
            size_t joint_index = static_cast<size_t>(msg.type) - static_cast<size_t>(ArmMsgType::HighSpdFeed1);
            if (joint_index < arm_high_spd_fb_.getNumCallers())
            {
                auto high_spd_fb = arm_high_spd_fb_.getValue();
                high_spd_fb.high_spd_feedbacks[joint_index] = msg.high_spd_feedbacks[joint_index];
                arm_high_spd_fb_.set(high_spd_fb, msg.timestamp, joint_index);
            }
            else
            {
                // 处理意外的关节索引。
                std::cerr << "Error: Invalid joint index (or joint index could not be inferred correctly) for "
                             "high-speed feedback: "
                          << joint_index << "\n";
            }
            break;
        }
        case ArmMsgType::LowSpdFeed1:
        case ArmMsgType::LowSpdFeed2:
        case ArmMsgType::LowSpdFeed3:
        case ArmMsgType::LowSpdFeed4:
        case ArmMsgType::LowSpdFeed5:
        case ArmMsgType::LowSpdFeed6:
        {
            // 更新各关节的低速反馈。
            // 更新各关节的高速反馈。
            size_t joint_index = static_cast<size_t>(msg.type) - static_cast<size_t>(ArmMsgType::LowSpdFeed1);
            if (joint_index < arm_low_spd_fb_.getNumCallers())
            {
                auto low_spd_fb = arm_low_spd_fb_.getValue();
                low_spd_fb.low_spd_feedbacks[joint_index] = msg.low_spd_feedbacks[joint_index];
                arm_low_spd_fb_.set(low_spd_fb, msg.timestamp, joint_index);
            }
            else
            {
                // 处理意外的关节索引。
                std::cerr << "Error: Invalid joint index (or joint index could not be inferred correctly) for "
                             "low-speed feedback: "
                          << joint_index << "\n";
            }
            break;
        }
        case ArmMsgType::FeedbackCurrentEndVelAccParam:
        {
            arm_current_end_vel_acc_.set(msg.arm_feedback_current_end_vel_acc_param, msg.timestamp);
            break;
        }
        case ArmMsgType::CrashProtectionRatingFeedback:
        {
            arm_crash_protection_rating_fb_.set(msg.arm_crash_protection_rating_feedback, msg.timestamp);
            break;
        }
        case ArmMsgType::GripperTeachingPendantParamFeedback:
        {
            arm_gripper_teaching_pendant_fb_.set(msg.arm_gripper_teaching_param_feedback, msg.timestamp);
            break;
        }
        case ArmMsgType::FeedbackCurrentMotorAngleLimitMaxSpd:
        {
            // all_motor_angle_limit_max_spd.motor[] 的更新位置。
            if (msg.arm_feedback_current_motor_angle_limit_max_spd.motor_num < 1 ||
                msg.arm_feedback_current_motor_angle_limit_max_spd.motor_num > 6)
            {
                // 处理意外的电机编号。
                std::cerr << "Error: Invalid motor number for current motor angle limit max speed: "
                          << msg.arm_feedback_current_motor_angle_limit_max_spd.motor_num << "\n";
            }
            else
            {
                arm_current_motor_angle_limit_max_spd_.set(
                    msg.arm_feedback_current_motor_angle_limit_max_spd, msg.timestamp
                );
                auto all_motor_angle_limit_max_spd = arm_all_motor_angle_limit_max_spd_.getValue();
                all_motor_angle_limit_max_spd.motor[msg.arm_feedback_current_motor_angle_limit_max_spd.motor_num - 1] =
                    msg.arm_feedback_current_motor_angle_limit_max_spd;
                arm_all_motor_angle_limit_max_spd_.set(
                    all_motor_angle_limit_max_spd, msg.timestamp,
                    msg.arm_feedback_current_motor_angle_limit_max_spd.motor_num - 1
                );
            }
            break;
        }
        case ArmMsgType::FeedbackCurrentMotorMaxAccLimit:
        {
            if (msg.arm_feedback_current_motor_max_acc_limit.joint_motor_num < 1 ||
                msg.arm_feedback_current_motor_max_acc_limit.joint_motor_num > 6)
            {
                std::cerr << "Error: Invalid motor number for current motor max acceleration limit: "
                          << msg.arm_feedback_current_motor_max_acc_limit.joint_motor_num << "\n";
            }
            else
            {
                arm_current_motor_max_acc_limit_.set(msg.arm_feedback_current_motor_max_acc_limit, msg.timestamp);
                auto all_motor_max_acc_limit = arm_all_motor_max_acc_limit_.getValue();
                all_motor_max_acc_limit.motor[msg.arm_feedback_current_motor_max_acc_limit.joint_motor_num - 1] =
                    msg.arm_feedback_current_motor_max_acc_limit;
                arm_all_motor_max_acc_limit_.set(
                    all_motor_max_acc_limit, msg.timestamp,
                    msg.arm_feedback_current_motor_max_acc_limit.joint_motor_num - 1
                );
            }
            break;
        }
        case ArmMsgType::JointCtrl12:
        {
            auto joint_ctrl = arm_joint_ctrl_msgs_.getValue();
            if (sdk_joint_limit_)
            {
                joint_ctrl.joint_1 = pm.clampJointMilliDeg(PiperParamManager::Joint::J1, msg.arm_joint_ctrl.joint_1);
                joint_ctrl.joint_2 = pm.clampJointMilliDeg(PiperParamManager::Joint::J2, msg.arm_joint_ctrl.joint_2);
            }
            else
            {
                joint_ctrl.joint_1 = msg.arm_joint_ctrl.joint_1;
                joint_ctrl.joint_2 = msg.arm_joint_ctrl.joint_2;
            }
            arm_joint_ctrl_msgs_.set(joint_ctrl, msg.timestamp, 0);
            break;
        }
        case ArmMsgType::JointCtrl34:
        {
            auto joint_ctrl = arm_joint_ctrl_msgs_.getValue();
            if (sdk_joint_limit_)
            {
                joint_ctrl.joint_3 = pm.clampJointMilliDeg(PiperParamManager::Joint::J3, msg.arm_joint_ctrl.joint_3);
                joint_ctrl.joint_4 = pm.clampJointMilliDeg(PiperParamManager::Joint::J4, msg.arm_joint_ctrl.joint_4);
            }
            else
            {
                joint_ctrl.joint_3 = msg.arm_joint_ctrl.joint_3;
                joint_ctrl.joint_4 = msg.arm_joint_ctrl.joint_4;
            }
            arm_joint_ctrl_msgs_.set(joint_ctrl, msg.timestamp, 1);
            break;
        }
        case ArmMsgType::JointCtrl56:
        {
            auto joint_ctrl = arm_joint_ctrl_msgs_.getValue();
            if (sdk_joint_limit_)
            {
                joint_ctrl.joint_5 = pm.clampJointMilliDeg(PiperParamManager::Joint::J5, msg.arm_joint_ctrl.joint_5);
                joint_ctrl.joint_6 = pm.clampJointMilliDeg(PiperParamManager::Joint::J6, msg.arm_joint_ctrl.joint_6);
            }
            else
            {
                joint_ctrl.joint_5 = msg.arm_joint_ctrl.joint_5;
                joint_ctrl.joint_6 = msg.arm_joint_ctrl.joint_6;
            }
            arm_joint_ctrl_msgs_.set(joint_ctrl, msg.timestamp, 2);
            break;
        }
        case ArmMsgType::GripperCtrl:
        {
            auto gripper_ctrl = msg.gripper_ctrl;
            if (sdk_gripper_limit_)
            {
                /// 警告：这里可能存在缺陷。Python 文档说明该控制反馈的单位是毫度，但当前却
                /// 使用了与夹爪状态反馈相同的微米限幅逻辑（夹爪状态反馈文档中的单位是微米）。
                gripper_ctrl.grippers_angle = pm.clampGripperMicrometers(gripper_ctrl.grippers_angle);
            }
            arm_gripper_ctrl_.set(gripper_ctrl, msg.timestamp);
            break;
        }
        case ArmMsgType::MotionCtrl2:
        {
            arm_motion_ctrl_code_151_.set(msg.arm_motion_ctrl_2, msg.timestamp);
            break;
        }
        case ArmMsgType::FirmwareRead:
        {
            // 单次查询的响应由若干帧组成；再多出的内容属于噪声，而不是版本标签。
            static constexpr size_t kMaxFirmwareBytes = 256;
            std::lock_guard<std::mutex> lock(firmware_data_mutex_);
            if (firmware_data_.size() < kMaxFirmwareBytes)
                firmware_data_.insert(firmware_data_.end(), msg.firmware_data.begin(), msg.firmware_data.end());
            break;
        }
        case ArmMsgType::InstructionResponseConfig:
        {
            arm_instruction_response_.set(msg.arm_set_instruction_response, msg.timestamp);
            break;
        }

        default:
            // 按需处理其他消息类型。
            break;
        }

        health.last_msg_type = msg.type;
        arm_health_.set(health, msg.timestamp);
    }
}

/// 根据最新测量的关节角计算各连杆的累计位姿。
std::vector<std::array<double, 6>> PiperInterfaceV2::getCalculatedFeedbackFK() const
{
    auto joint_fb = getArmJointStates();

    if (!joint_fb.is_valid)
    {
        std::cerr << "Error: Joint feedback is not valid, cannot calculate forward kinematics.\n";
    }

    return fk_->calcFK(
        {joint_fb.value.joint_1 * MILLIDEG2RAD, // 从毫度转换为弧度。
         joint_fb.value.joint_2 * MILLIDEG2RAD, joint_fb.value.joint_3 * MILLIDEG2RAD,
         joint_fb.value.joint_4 * MILLIDEG2RAD, joint_fb.value.joint_5 * MILLIDEG2RAD,
         joint_fb.value.joint_6 * MILLIDEG2RAD}
    );
}

/// 根据最新下发的关节目标计算各连杆的累计位姿。
std::vector<std::array<double, 6>> PiperInterfaceV2::getCalculatedControlFK() const
{
    auto joint_ctrl = getArmJointCtrlMsgs();
    if (!joint_ctrl.is_valid)
    {
        std::cerr << "Error: Joint control is not valid, cannot calculate forward kinematics.\n";
    }
    return fk_->calcFK(
        {joint_ctrl.value.joint_1 * MILLIDEG2RAD, // 从毫度转换为弧度。
         joint_ctrl.value.joint_2 * MILLIDEG2RAD, joint_ctrl.value.joint_3 * MILLIDEG2RAD,
         joint_ctrl.value.joint_4 * MILLIDEG2RAD, joint_ctrl.value.joint_5 * MILLIDEG2RAD,
         joint_ctrl.value.joint_6 * MILLIDEG2RAD}
    );
}

/// 检查连接状态后编码并发送一条逻辑消息。
bool PiperInterfaceV2::sendPiperMsg(const PiperMessage &msg)
{
    if (!connected_.load(std::memory_order_relaxed))
    {
        std::cerr << "Error: Cannot send message, interface is not connected.\n";
        return false;
    }
    struct can_frame tx
    {
    };
    if (!parser_->encodeMessage(msg, tx))
    {
        std::cerr << "Error: Failed to encode Piper message.\n";
        return false;
    }
    std::vector<uint8_t> data(tx.data, tx.data + tx.can_dlc);
    if (!arm_can_->sendCanMessage(tx.can_id, data))
    {
        std::cerr << "Error: Failed to send CAN message.\n";
        return false;
    }
    return true;
}

/// 向全部六个关节和夹爪广播电机使能命令。
bool PiperInterfaceV2::enableRobot()
{
    // 向机械臂发送使能命令。
    PiperMessage msg;
    msg.type = ArmMsgType::MotorEnableDisableConfig;
    msg.arm_motor_enable = ArmMsgMotorEnableDisableConfig({7, 0x02});
    return sendPiperMsg(msg);
}

/// 向全部六个关节和夹爪广播电机失能命令。
bool PiperInterfaceV2::disableRobot()
{
    // 向机械臂发送失能命令。
    PiperMessage msg;
    msg.type = ArmMsgType::MotorEnableDisableConfig;
    msg.arm_motor_enable = ArmMsgMotorEnableDisableConfig({7, 0x01});
    return sendPiperMsg(msg);
}

/// 发送缓存的 0x151 运动模式数据。
/// @warning 调用方必须持有 `ctrl_151_tx_mutex_`。
bool PiperInterfaceV2::sendCommandedMotionCtrlLocked()
{
    // 调用方必须持有 `ctrl_151_tx_mutex_`。
    PiperMessage msg;
    msg.type = ArmMsgType::MotionCtrl2;
    msg.arm_motion_ctrl_2 = ctrl_151_tx_;
    return sendPiperMsg(msg);
}

/// 替换完整的运动模式缓存，并以一个 0x151 帧发送。
bool PiperInterfaceV2::sendMotionCtrl2(
    CtrlMode ctrl_mode, MoveMode move_mode, uint8_t move_spd_rate_ctrl, MitMode mit_mode, uint8_t residence_time,
    InstallationPos installation_pos
)
{
    if (move_spd_rate_ctrl > 100)
        move_spd_rate_ctrl = 100;
    std::lock_guard<std::mutex> lock(ctrl_151_tx_mutex_);
    ctrl_151_tx_ = ArmMsgMotionCtrl_2{
        static_cast<uint8_t>(ctrl_mode),
        static_cast<uint8_t>(move_mode),
        move_spd_rate_ctrl,
        static_cast<uint8_t>(mit_mode),
        residence_time,
        static_cast<uint8_t>(installation_pos),
    };
    return sendCommandedMotionCtrlLocked();
}

/// 仅更新控制源字段，并重新发送缓存的运动模式状态。
bool PiperInterfaceV2::setCtrlMode(CtrlMode ctrl_mode)
{
    std::lock_guard<std::mutex> lock(ctrl_151_tx_mutex_);
    ctrl_151_tx_.ctrl_mode = static_cast<uint8_t>(ctrl_mode);
    return sendCommandedMotionCtrlLocked();
}

/// 仅更新运动模式字段，并重新发送缓存的运动模式状态。
bool PiperInterfaceV2::setMoveMode(MoveMode move_mode)
{
    std::lock_guard<std::mutex> lock(ctrl_151_tx_mutex_);
    ctrl_151_tx_.move_mode = static_cast<uint8_t>(move_mode);
    return sendCommandedMotionCtrlLocked();
}

/// 更新速度上限字段，将其限制在 100% 以内，并重新发送缓存状态。
bool PiperInterfaceV2::setSpeedPercentage(uint8_t percentage)
{
    if (percentage > 100)
        percentage = 100;
    std::lock_guard<std::mutex> lock(ctrl_151_tx_mutex_);
    ctrl_151_tx_.move_spd_rate_ctrl = percentage;
    return sendCommandedMotionCtrlLocked();
}

/// 仅更新 MIT 模式字段，并重新发送缓存的运动模式状态。
bool PiperInterfaceV2::setMitMode(MitMode mit_mode)
{
    std::lock_guard<std::mutex> lock(ctrl_151_tx_mutex_);
    ctrl_151_tx_.mit_mode = static_cast<uint8_t>(mit_mode);
    return sendCommandedMotionCtrlLocked();
}

/// 仅更新离线轨迹停留时间，并重新发送缓存状态。
bool PiperInterfaceV2::setResidenceTime(uint8_t seconds)
{
    std::lock_guard<std::mutex> lock(ctrl_151_tx_mutex_);
    ctrl_151_tx_.residence_time = seconds;
    return sendCommandedMotionCtrlLocked();
}

/// 仅更新安装姿态字段，并重新发送缓存状态。
bool PiperInterfaceV2::setInstallationPos(InstallationPos installation_pos)
{
    std::lock_guard<std::mutex> lock(ctrl_151_tx_mutex_);
    ctrl_151_tx_.installation_pos = static_cast<uint8_t>(installation_pos);
    return sendCommandedMotionCtrlLocked();
}

/// 返回本接口最近一次下发的运动模式数据副本。
ArmMsgMotionCtrl_2 PiperInterfaceV2::getCommandedMotionCtrlState() const
{
    std::lock_guard<std::mutex> lock(ctrl_151_tx_mutex_);
    return ctrl_151_tx_;
}

/// 发送主/从臂角色和 CAN ID 偏移配置。
bool PiperInterfaceV2::setMasterSlaveConfig(
    LinkageConfig linkage_config, CanIdOffset feedback_offset, CanIdOffset ctrl_offset, CanIdOffset linkage_offset
)
{
    PiperMessage msg;
    msg.type = ArmMsgType::MasterSlaveModeConfig;
    msg.arm_ms_config = ArmMsgMasterSlaveModeConfig{
        static_cast<uint8_t>(linkage_config),
        static_cast<uint8_t>(feedback_offset),
        static_cast<uint8_t>(ctrl_offset),
        static_cast<uint8_t>(linkage_offset),
    };
    return sendPiperMsg(msg);
}

/// 发送一帧夹爪位置/力矩/状态命令。
bool PiperInterfaceV2::controlGripper(int32_t grippers_angle, uint16_t grippers_effort, GripperStatusCode status_code)
{
    PiperMessage msg;
    msg.type = ArmMsgType::GripperCtrl;
    msg.gripper_ctrl = ArmMsgGripperCtrl{
        grippers_angle,
        grippers_effort,
        static_cast<uint8_t>(status_code),
        static_cast<uint8_t>(GripperSetZero::NoOp),
    };
    return sendPiperMsg(msg);
}

/// 在驱动器未使能的情况下发送一次性的夹爪零点锁存命令。
bool PiperInterfaceV2::setGripperZero()
{
    // 与官方 piper_set_gripper_zero.py 一致：发送 status_code=Disable，使夹爪在锁存零点参考时
    // 不会主动驱动。该一次性命令会忽略角度/力矩字段。
    PiperMessage msg;
    msg.type = ArmMsgType::GripperCtrl;
    msg.gripper_ctrl = ArmMsgGripperCtrl{
        0,
        0,
        static_cast<uint8_t>(GripperStatusCode::Disable),
        static_cast<uint8_t>(GripperSetZero::SetZero),
    };
    return sendPiperMsg(msg);
}

/// 将六个关节目标拆分为三个串行发送的 CAN 帧。
bool PiperInterfaceV2::controlJoints(
    int32_t joint_1_millideg, int32_t joint_2_millideg, int32_t joint_3_millideg, int32_t joint_4_millideg,
    int32_t joint_5_millideg, int32_t joint_6_millideg
)
{
    // 机械臂将关节目标拆分到三个 CAN 帧：1+2 -> 0x155、3+4 -> 0x156、5+6 -> 0x157。
    // 每次打包同一个 `arm_joint_ctrl` 结构体，仅消息类型不同，由解析器决定哪两个 int32 字段写入总线。
    PiperMessage msg;
    msg.arm_joint_ctrl = ArmMsgJointValues{
        joint_1_millideg, joint_2_millideg, joint_3_millideg,
        joint_4_millideg, joint_5_millideg, joint_6_millideg,
    };
    std::lock_guard<std::mutex> lock(multipart_tx_mutex_);
    msg.type = ArmMsgType::JointCtrl12;
    if (!sendPiperMsg(msg))
        return false;
    msg.type = ArmMsgType::JointCtrl34;
    if (!sendPiperMsg(msg))
        return false;
    msg.type = ArmMsgType::JointCtrl56;
    return sendPiperMsg(msg);
}

/// 将笛卡尔位姿目标拆分为三个串行发送的 CAN 帧。
bool PiperInterfaceV2::controlEndPose(int32_t x_um, int32_t y_um, int32_t z_um, int32_t rx_md, int32_t ry_md, int32_t rz_md)
{
    PiperMessage msg;
    msg.arm_motion_ctrl_cartesian = ArmMsgEndPose{x_um, y_um, z_um, rx_md, ry_md, rz_md};
    std::lock_guard<std::mutex> lock(multipart_tx_mutex_);
    msg.type = ArmMsgType::MotionCtrlCartesian1;
    if (!sendPiperMsg(msg))
        return false;
    msg.type = ArmMsgType::MotionCtrlCartesian2;
    if (!sendPiperMsg(msg))
        return false;
    msg.type = ArmMsgType::MotionCtrlCartesian3;
    return sendPiperMsg(msg);
}

/// 先对浮点数限幅，再线性映射为 N 位无符号整数。
/// 与 piper_sdk 的 `FloatToUint(value, min, max, bits)` 行为一致。
static uint32_t floatToUintRange(double value, double min, double max, int bits)
{
    if (value < min)
        value = min;
    if (value > max)
        value = max;
    const double span = max - min;
    const uint32_t max_int = (uint32_t{1} << bits) - 1u;
    // 与官方 Python SDK 的 int((value - offset) * max / span) 保持一致。
    // 使用截断而非四舍五入，避免相同浮点输入产生不同的线上整数值。
    return static_cast<uint32_t>((value - min) / span * max_int);
}

/// 打包并发送单个关节的 MIT 位置/速度/增益/力矩字段。
bool PiperInterfaceV2::controlJointMit(
    uint8_t motor_num, double pos_rad, double vel, double kp, double kd, double torque
)
{
    if (motor_num < 1 || motor_num > 6)
    {
        std::cerr << "controlJointMit: motor_num " << int(motor_num) << " out of range [1,6]\n";
        return false;
    }
    if (!std::isfinite(pos_rad) || !std::isfinite(vel) || !std::isfinite(kp) ||
        !std::isfinite(kd) || !std::isfinite(torque))
    {
        std::cerr << "controlJointMit: all command values must be finite\n";
        return false;
    }

    const size_t idx = motor_num - 1;
    const double torque_c = PiperParamManager::mitTorqueC()[idx];
    const double torque_limit = mitTorqueLimit(idx);

    const double clamped_torque = std::clamp(torque, -torque_limit, torque_limit);
    // DEFAULT 固件由 SDK 同时除 b*c；V183/V188 固件的主控已经处理 b。
    const double normalized_torque =
        clamped_torque /
        (firmware_protocol_ == PiperFirmwareProtocol::Default
             ? PiperParamManager::mitTorqueB()[idx] * torque_c
             : torque_c);
    const uint16_t pos_packed = static_cast<uint16_t>(floatToUintRange(pos_rad, -12.5, 12.5, 16));
    const uint16_t vel_packed = static_cast<uint16_t>(floatToUintRange(vel, -45.0, 45.0, 12));
    const uint16_t kp_packed = static_cast<uint16_t>(floatToUintRange(kp, 0.0, 500.0, 12));
    const uint16_t kd_packed = static_cast<uint16_t>(floatToUintRange(kd, -5.0, 5.0, 12));
    const uint16_t t_packed =
        firmware_protocol_ == PiperFirmwareProtocol::V188
            ? static_cast<uint16_t>(floatToUintRange(normalized_torque, -16.0, 16.0, 12))
            : static_cast<uint16_t>(floatToUintRange(normalized_torque, -8.0, 8.0, 8));

    PiperMessage msg;
    msg.arm_joint_mit_ctrl.motors[idx] = ArmMsgJointMitCtrl{pos_packed, vel_packed, kp_packed, kd_packed, t_packed, 0};
    msg.type = static_cast<ArmMsgType>(static_cast<int>(ArmMsgType::JointMitCtrl1) + idx);
    return sendPiperMsg(msg);
}

/// 发送急停、轨迹控制和拖动示教的组合命令。
bool PiperInterfaceV2::sendMotionCtrl1(EmergencyStop emergency_stop, TrackCtrl track_ctrl, DragTeachCtrl drag_teach_ctrl)
{
    PiperMessage msg;
    msg.type = ArmMsgType::MotionCtrl1;
    msg.arm_motion_ctrl_1 = ArmMsgMotionCtrl_1{};
    msg.arm_motion_ctrl_1.emergency_stop = static_cast<uint8_t>(emergency_stop);
    msg.arm_motion_ctrl_1.track_ctrl = static_cast<uint8_t>(track_ctrl);
    msg.arm_motion_ctrl_1.grag_teach_ctrl = static_cast<uint8_t>(drag_teach_ctrl);
    return sendPiperMsg(msg);
}

/// 在 0x150 帧上发送急停停止/恢复命令。
bool PiperInterfaceV2::emergencyStop(EmergencyStop mode)
{
    return sendMotionCtrl1(mode, TrackCtrl::Disable, DragTeachCtrl::Disable);
}

/// 在 0x150 帧上发送固件复位/恢复命令。
bool PiperInterfaceV2::resetPiper()
{
    // 与 Python 的 ResetPiper() 一致：在 0x150 消息中设置 emergency_stop=Resume。
    return sendMotionCtrl1(EmergencyStop::Resume, TrackCtrl::Disable, DragTeachCtrl::Disable);
}

/// 发送一个 MoveC 坐标点选择指令（起点/中点/终点）。
bool PiperInterfaceV2::moveCAxisUpdate(MoveCInstructionPoint point)
{
    PiperMessage msg;
    msg.type = ArmMsgType::CircularPatternCoordNumUpdateCtrl;
    msg.arm_circular_ctrl.instruction_num = static_cast<uint8_t>(point);
    return sendPiperMsg(msg);
}

/// 发送单个电机的使能命令。
bool PiperInterfaceV2::enableMotor(MotorIndex motor)
{
    PiperMessage msg;
    msg.type = ArmMsgType::MotorEnableDisableConfig;
    msg.arm_motor_enable = ArmMsgMotorEnableDisableConfig{static_cast<uint8_t>(motor), 0x02};
    return sendPiperMsg(msg);
}

/// 发送单个电机的失能命令。
bool PiperInterfaceV2::disableMotor(MotorIndex motor)
{
    PiperMessage msg;
    msg.type = ArmMsgType::MotorEnableDisableConfig;
    msg.arm_motor_enable = ArmMsgMotorEnableDisableConfig{static_cast<uint8_t>(motor), 0x01};
    return sendPiperMsg(msg);
}

/// 发送关节零点/加速度/错误清除配置帧。
bool PiperInterfaceV2::sendJointConfig(
    MotorIndex motor, ConfigEffective set_zero, ConfigEffective acc_effective, uint16_t max_joint_acc,
    ConfigEffective clear_error
)
{
    PiperMessage msg;
    msg.type = ArmMsgType::JointConfig;
    msg.arm_joint_config = ArmMsgJointConfig{};
    msg.arm_joint_config.joint_motor_num = static_cast<uint8_t>(motor);
    msg.arm_joint_config.set_motor_current_pos_as_zero = static_cast<uint8_t>(set_zero);
    msg.arm_joint_config.acc_param_config_is_effective_or_not = static_cast<uint8_t>(acc_effective);
    msg.arm_joint_config.max_joint_acc = max_joint_acc;
    msg.arm_joint_config.clear_joint_err = static_cast<uint8_t>(clear_error);
    return sendPiperMsg(msg);
}

/// 将指定关节的当前位置锁存为零点。
bool PiperInterfaceV2::setJointAsCurrentZero(MotorIndex motor)
{
    return sendJointConfig(motor, ConfigEffective::Apply, ConfigEffective::NoChange, 0, ConfigEffective::NoChange);
}

/// 为单个关节设置新的最大加速度。
bool PiperInterfaceV2::setJointMaxAcc(MotorIndex motor, uint16_t max_joint_acc)
{
    return sendJointConfig(motor, ConfigEffective::NoChange, ConfigEffective::Apply, max_joint_acc, ConfigEffective::NoChange);
}

/// 清除单个关节已锁存的错误标志。
bool PiperInterfaceV2::clearJointError(MotorIndex motor)
{
    return sendJointConfig(motor, ConfigEffective::NoChange, ConfigEffective::NoChange, 0, ConfigEffective::Apply);
}

/// 在一个帧中发送各电机的角度限制和最大速度。
bool PiperInterfaceV2::setMotorAngleLimitsMaxSpeed(
    MotorIndex motor, int16_t max_angle_01deg, int16_t min_angle_01deg, int16_t max_spd_001rad
)
{
    PiperMessage msg;
    msg.type = ArmMsgType::MotorAngleLimitMaxSpdSet;
    msg.arm_motor_angle_limit_max_spd_set = ArmMsgCurrentMotorAngleLimitMaxSpd{
        static_cast<uint8_t>(motor), max_angle_01deg, min_angle_01deg, max_spd_001rad
    };
    return sendPiperMsg(msg);
}

/// 仅设置最大速度，保持角度限制字段不变。
bool PiperInterfaceV2::setMotorMaxSpeed(MotorIndex motor, int16_t max_spd_001rad)
{
    // 角度限制字段使用 0x7FFF 可让固件 V1.5-2+ 保持这些值不变。
    constexpr int16_t LEAVE = static_cast<int16_t>(0x7FFF);
    return setMotorAngleLimitsMaxSpeed(motor, LEAVE, LEAVE, max_spd_001rad);
}

/// 发送新的末端速度与加速度限制。
bool PiperInterfaceV2::setEndVelAccLimits(
    int16_t max_linear_vel_001m_per_s, int16_t max_angular_vel_001rad_per_s, int16_t max_linear_acc_001m_per_s2,
    int16_t max_angular_acc_001rad_per_s2
)
{
    PiperMessage msg;
    msg.type = ArmMsgType::EndVelAccParamConfig;
    msg.arm_end_vel_acc_param_config = ArmMsgCurrentEndVelAccParam{
        max_linear_vel_001m_per_s, max_angular_vel_001rad_per_s,
        max_linear_acc_001m_per_s2, max_angular_acc_001rad_per_s2,
    };
    return sendPiperMsg(msg);
}

/// 发送各关节的碰撞保护灵敏度等级。
bool PiperInterfaceV2::setCrashProtectionLevels(uint8_t j1, uint8_t j2, uint8_t j3, uint8_t j4, uint8_t j5, uint8_t j6)
{
    PiperMessage msg;
    msg.type = ArmMsgType::CrashProtectionRatingConfig;
    msg.arm_crash_protection_rating_config = ArmMsgCrashProtectionRatingConfig{j1, j2, j3, j4, j5, j6};
    return sendPiperMsg(msg);
}

/// 发送多用途参数查询或配置请求。
bool PiperInterfaceV2::sendArmParamEnquiryAndConfig(
    ParamEnquiry param_enquiry, ParamSetting param_setting, PeriodicFeedback48x periodic_feedback,
    ConfigEffective end_load_effective, EndLoad set_end_load
)
{
    PiperMessage msg;
    msg.type = ArmMsgType::ParamEnquiryAndConfig;
    msg.arm_param_enquiry_and_config = ArmMsgParamEnquiryAndConfig{};
    msg.arm_param_enquiry_and_config.param_enquiry = static_cast<uint8_t>(param_enquiry);
    msg.arm_param_enquiry_and_config.param_setting = static_cast<uint8_t>(param_setting);
    msg.arm_param_enquiry_and_config.data_feedback_0x48x = static_cast<uint8_t>(periodic_feedback);
    msg.arm_param_enquiry_and_config.end_load_param_setting_effective = static_cast<uint8_t>(end_load_effective);
    msg.arm_param_enquiry_and_config.set_end_load = static_cast<uint8_t>(set_end_load);
    return sendPiperMsg(msg);
}

/// 发送可选的示教器夹爪配置。
bool PiperInterfaceV2::setGripperTeachingPendantParam(
    uint8_t teaching_range_per, uint8_t max_range_mm, uint8_t teaching_friction
)
{
    PiperMessage msg;
    msg.type = ArmMsgType::GripperTeachingPendantParamConfig;
    msg.arm_gripper_teaching_param_config =
        ArmMsgGripperTeachingPendantParam{teaching_range_per, max_range_mm, teaching_friction};
    return sendPiperMsg(msg);
}

/// 发送原始 0x191 主臂回零请求。
bool PiperInterfaceV2::requestMasterArmMoveToHome(MasterArmHomeMode mode)
{
    if (!connected_.load(std::memory_order_relaxed))
    {
        std::cerr << "requestMasterArmMoveToHome: not connected.\n";
        return false;
    }
    // 0x191 按 Python SDK 的方式原样发送，目前未经过编码器。
    std::vector<uint8_t> payload(8, 0);
    payload[0] = 0x01;
    switch (mode)
    {
    case MasterArmHomeMode::RestoreMasterSlaveMode:
        // {0x01, 0, 0, 0, 0, 0, 0, 0}
        break;
    case MasterArmHomeMode::MasterArmReturnToZero:
        payload[1] = 0x01;
        payload[2] = 0x01;
        break;
    case MasterArmHomeMode::BothMasterAndSlaveReturnToZero:
        payload[2] = 0x01;
        break;
    }
    return arm_can_->sendCanMessage(0x191, payload);
}

/// 查询全部六个电机的角度/速度和加速度限制。
bool PiperInterfaceV2::searchAllMotorLimits()
{
    for (size_t motor_num = 1; motor_num <= PiperMessage::num_joints; ++motor_num)
    {
        PiperMessage msg1;
        msg1.type = ArmMsgType::SearchMotorMaxAngleSpdAccLimit;
        msg1.arm_search_motor_max_angle_spd_acc_limit =
            ArmMsgSearchMotorMaxAngleSpdAccLimit({static_cast<uint8_t>(motor_num), 0x01});
        if (!sendPiperMsg(msg1))
        {
            std::cerr << "Error: Failed to send search angle/speed limit for motor " << motor_num << ".\n";
            return false;
        }

        PiperMessage msg2;
        msg2.type = ArmMsgType::SearchMotorMaxAngleSpdAccLimit;
        msg2.arm_search_motor_max_angle_spd_acc_limit =
            ArmMsgSearchMotorMaxAngleSpdAccLimit({static_cast<uint8_t>(motor_num), 0x02});
        if (!sendPiperMsg(msg2))
        {
            std::cerr << "Error: Failed to send search acc limits for motor " << motor_num << ".\n";
            return false;
        }
    }
    return true;
}

/// 清空缓存的限制值，查询全部电机，并通过重试等待所有回复。
bool PiperInterfaceV2::waitForMotorLimits(std::chrono::milliseconds timeout, std::chrono::milliseconds retry_interval)
{
    using clock = std::chrono::steady_clock;
    const auto deadline = clock::now() + timeout;
    // 成功必须以求这些查询收到响应为准，而不是沿用上一次会话的缓存。
    arm_all_motor_angle_limit_max_spd_.reset();
    arm_all_motor_max_acc_limit_.reset();
    auto last_sent = clock::now();
    if (!searchAllMotorLimits())
        return false; // 未连接或总线不可用，继续等待也无济于事。
    while (!(arm_all_motor_angle_limit_max_spd_.isValid() && arm_all_motor_max_acc_limit_.isValid()))
    {
        if (clock::now() >= deadline)
            return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        if (clock::now() - last_sent >= retry_interval)
        {
            searchAllMotorLimits();
            last_sent = clock::now();
        }
    }
    return true;
}

/// 清空固件缓冲区并发送固件版本查询。
bool PiperInterfaceV2::sendFirmwareQuery()
{
    if (!connected_.load(std::memory_order_relaxed))
    {
        std::cerr << "Error: Cannot send message, interface is not connected.\n";
        return false;
    }

    std::vector<uint8_t> data{0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint16_t can_id = 0x4AF;

    {
        // 每次查询都使用独立的响应缓冲区，因此固件升级后重新查询不会继续上报旧版本标签。
        std::lock_guard<std::mutex> lock(firmware_data_mutex_);
        firmware_data_.clear();
    }
    if (!arm_can_->sendCanMessage(can_id, data))
    {
        std::cerr << "Error: Failed to send firmware query CAN message.\n";
        return false;
    }
    return true;
}

/// `sendFirmwareQuery()` 的公开别名。
bool PiperInterfaceV2::requestFirmwareVersion() { return sendFirmwareQuery(); }

/// 从累计的响应字节中提取 `S-V...` 固件标签。
std::optional<std::string> PiperInterfaceV2::getFirmwareVersion() const
{
    // 与 Python piper_sdk 的 GetPiperFirmwareVersion 一致：在流式固件信息字节中定位 "S-V"
    // 标记，并返回其后的 8 字节标签。
    static constexpr char marker[] = "S-V";
    static constexpr size_t marker_len = sizeof(marker) - 1; // 不包含末尾的空字符。
    static constexpr size_t version_len = 8;

    std::lock_guard<std::mutex> lock(firmware_data_mutex_);
    if (firmware_data_.size() < marker_len)
        return std::nullopt;

    for (size_t i = 0; i + marker_len <= firmware_data_.size(); ++i)
    {
        if (std::memcmp(firmware_data_.data() + i, marker, marker_len) == 0)
        {
            // 标签可能跨多个帧，只有完整到达后才返回。
            if (i + version_len > firmware_data_.size())
                return std::nullopt;
            return std::string(firmware_data_.begin() + i, firmware_data_.begin() + i + version_len);
        }
    }
    return std::nullopt;
}

void PiperInterfaceV2::setFirmwareProtocol(PiperFirmwareProtocol protocol)
{
    firmware_protocol_ = protocol;
    parser_->setFirmwareProtocol(protocol);
}

bool PiperInterfaceV2::configureFirmwareProtocolFromVersion()
{
    const auto firmware = getFirmwareVersion();
    if (!firmware)
        return false;
    const auto protocol = PiperParamManager::firmwareProtocolFromVersion(*firmware);
    if (!protocol)
        return false;
    setFirmwareProtocol(*protocol);
    return true;
}

double PiperInterfaceV2::mitTorqueLimit(std::size_t joint_index) const
{
    return PiperParamManager::mitTorqueLimit(joint_index, firmware_protocol_);
}

} // piper_cpp 命名空间
