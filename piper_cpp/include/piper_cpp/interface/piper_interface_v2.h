#pragma once

#include <array>
#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "piper_cpp/fk.h"
#include "piper_cpp/interface/timed_freq_state.h"
#include "piper_cpp/piper_params.h"
#include "piper_cpp/protocol/piper_parser_base.h"
#include "piper_cpp/std_can_interface.h"
#include "piper_cpp/types/types.h"

namespace piper_cpp
{
class PiperInterfaceV2
{
public:
    /// 构造接口对象，但暂不打开 CAN 端口；准备与机械臂通信时再调用 `connectPort()`。
    ///
    /// @param can_name           SocketCAN 接口名称（例如 `"can0"`）。
    /// @param judge_flag         为 true 时，在 `connectPort` 期间执行 CAN 总线健康检查，
    ///                           确认总线已启动且数据帧正常流动后再继续。
    /// @param auto_init          为 true 时自动启动底层 SocketCAN 接口；否则由调用方负责
    ///                           配置接口（例如执行 `ip link set can0 up`）。
    /// @param dh_offset          为 true 时在正运动学计算中应用厂商提供的 DH 参数偏移。
    ///                           除非使用自定义模型，否则应保持为 true。
    /// @param sdk_joint_limit    为 true 时，在收到关节反馈后立即将数值限制到 SDK 已知的
    ///                           各关节范围内。该保护会损失原始精度，若需要原始值请设为 false。
    /// @param sdk_gripper_limit  为 true 时，在收到夹爪反馈后立即将数值限制到 SDK 已知的
    ///                           范围内。该保护会损失原始精度，若需要原始值请设为 false。
    PiperInterfaceV2(
        std::string can_name, bool judge_flag = true, bool auto_init = true, bool dh_offset = true,
        bool sdk_joint_limit = false, bool sdk_gripper_limit = false
    );

    /// 在已打开的传输层之上构造接口，例如接管调用方已打开的套接字。
    /// 主要用于测试：测试通过 socketpair 而非 CAN 总线驱动接口。
    /// `can` 不能为空且只能使用一次；断开连接后，`connectPort()` 无法再次打开它。
    /// 其余参数含义同上。
    PiperInterfaceV2(
        std::unique_ptr<StdCanInterface> can, bool dh_offset = true, bool sdk_joint_limit = false,
        bool sdk_gripper_limit = false
    );

    /// 析构函数；如果尚未调用过 `disconnectPort()`，则自动调用。
    ~PiperInterfaceV2();

    /// 打开 CAN 端口，可选地发送初始状态查询命令，并可选地启动后台接收线程。
    /// 该操作是幂等的：对已连接的接口再次调用不会执行任何操作，并返回 true。
    ///
    /// 返回后，状态读取接口（`getArmJointStates()`、`getGripperStates()` 等）会在几百毫秒内
    /// 开始填充数据。
    ///
    /// @param can_init       为 true 时，打开端口后执行 CAN 总线健康检查。怀疑总线或机械臂
    ///                       未就绪时建议启用。
    /// @param piper_init     为 true 时，发送初始查询命令（电机限制搜索、固件版本），使对应的
    ///                       状态缓存开始填充。除非计划手动查询，否则应保持为 true。
    /// @param start_threads  为 true 时，启动负责状态缓存的后台 CAN 接收线程。正常使用时保持
    ///                       为 true；仅当要把读取循环集成到自己的线程或事件系统时才设为 false。
    /// @return 端口已打开（或原本已打开）时返回 true；初始化失败时返回 false。
    bool connectPort(bool can_init = false, bool piper_init = true, bool start_threads = true);

    /// 停止后台接收线程（如果正在运行）、关闭 CAN 端口并清空所有缓存状态，避免后续会话读取
    /// 本次会话的反馈。该函数会唤醒阻塞接收中的线程并等待其退出，因此即使总线静默也能及时返回。
    /// `timeout` 当前未使用，仅用于保持 API 兼容。该操作是幂等的。
    void disconnectPort(std::chrono::milliseconds timeout = std::chrono::milliseconds{100});

    /// 发送一次性启动查询：各电机的角度/速度限制、各电机的加速度限制以及固件版本查询。
    /// 对应的状态缓存会在收到少量 CAN 帧后开始填充。当 `piper_init=true` 时，`connectPort`
    /// 已经调用过该函数，因此通常无需直接调用；仅在复位机械臂后需要重新获取限制时使用。
    void piperInit();

    /// 丢弃缓存的限制值，然后阻塞等待所有电机返回两类限制查询结果；期间每隔 `retry_interval`
    /// 重发查询，避免丢帧导致汇总数据始终无效。调用前必须已启动接收线程。若首次发送失败或
    /// 在 `timeout` 之前仍未完成，则返回 false。
    bool waitForMotorLimits(
        std::chrono::milliseconds timeout = std::chrono::milliseconds{2000},
        std::chrono::milliseconds retry_interval = std::chrono::milliseconds{200}
    );

    // ---- 状态读取接口 ----------------------------------------------------------------------
    //
    // 以下所有读取接口都返回 `StateSnapshot<T>`，其中包含最新收到的消息载荷及其新鲜度元数据：
    //   - `value`        ：消息载荷本身
    //   - `timestamp`    ：最后一次更新的 Unix 时间戳（秒，double）
    //   - `hz`           ：根据相邻消息到达间隔测得的更新频率
    //   - `is_valid`     ：本次会话中消息的每个部分都至少收到过一次后为 true
    //   - `is_healthy`   ：对于周期反馈，最近一秒内所有部分均到达时保持 true；
    //                      查询响应和命令回显在收到后保持健康状态
    //
    // 这五个字段描述的是同一次更新。从 `connectPort` 返回到首个对应 CAN 帧到达之前，
    // `is_valid` 为 false；调用 `disconnectPort` 清空所有缓存后也会恢复为 false。
    // 可使用 `is_healthy` 检测反馈是否停滞或丢失。

    /// 最新机械臂状态：控制模式、运动状态、错误码、示教状态等。
    /// 机械臂连接后约以 200 Hz 更新，用于驱动 `getArmHealth()` 中的状态字段。
    StateSnapshot<ArmMsgFeedbackStatus> getArmStatus() const { return StateSnapshot(arm_status_); }

    /// 最新的笛卡尔空间末端位姿（X/Y/Z 单位为 0.001 mm，RX/RY/RZ 单位为 0.001 度）。
    /// 由三个 CAN 帧重组而成；三帧均至少到达一次后，`is_valid` 变为 true。
    StateSnapshot<ArmMsgEndPose> getArmEndPose() const { return StateSnapshot(arm_end_pose_); }

    /// 最新的实测关节角度（joint_1..joint_6，单位均为 0.001 度）。
    /// 由三个 CAN 帧重组而成；三帧均到达后，`is_valid` 变为 true。
    StateSnapshot<ArmMsgJointValues> getArmJointStates() const { return StateSnapshot(arm_joint_states_); }

    /// 最新的夹爪反馈：夹爪位置（0.001 mm）、力矩（0.001 N*m），以及
    /// `value.foc_status` 中的逐位状态标志（使能、回零、错误等）。约以 200 Hz 更新。
    StateSnapshot<ArmMsgFeedbackGripper> getGripperStates() const { return StateSnapshot(arm_gripper_msgs_); }

    /// 各关节高速反馈：六个关节各自的电机速度、电流、位置和计算力矩。每个关节约以 200 Hz 更新。
    StateSnapshot<ArmMsgFeedbackHighSpdArray> getArmHighSpeedFeedbacks() const
    {
        return StateSnapshot(arm_high_spd_fb_);
    }

    /// 各关节低速反馈：总线电压、FOC 与电机温度、驱动器状态位（使能、错误、过流等）以及
    /// 总线电流。每个关节约以 40 Hz 更新。
    /// `isEnabled()` 检查的是 `value.low_spd_feedbacks[i].foc_status.driver_enable_status`。
    StateSnapshot<ArmMsgFeedbackLowSpdArray> getArmLowSpeedFeedbacks() const { return StateSnapshot(arm_low_spd_fb_); }

    /// 机械臂当前设置的末端速度/加速度限制（0.001 m/s、0.001 rad/s 等）。该消息属于响应消息，
    /// 仅在启用周期反馈请求或调用 `sendArmParamEnquiryAndConfig(EndVelAcc)` 后才会填充。
    /// 由于它可能以流式方式发送，因此保留 1 秒健康超时；若只做一次性查询，请根据 `is_valid` 判断。
    StateSnapshot<ArmMsgCurrentEndVelAccParam> getArmCurrentEndVelAcc() const
    {
        return StateSnapshot(arm_current_end_vel_acc_);
    }

    /// 机械臂当前配置的各关节碰撞保护等级（每个关节 0-8）。
    /// 该消息属于响应消息，在调用 `sendArmParamEnquiryAndConfig(CrashProtectionLevel)` 后填充。
    StateSnapshot<ArmMsgCrashProtectionRatingConfig> getArmCrashProtectionRating() const
    {
        return StateSnapshot(arm_crash_protection_rating_fb_);
    }

    /// 机械臂当前配置的示教器夹爪参数。该消息属于响应消息，在执行相应参数查询后填充。
    /// 需要固件 V1.5-2 或更高版本。
    StateSnapshot<ArmMsgGripperTeachingPendantParam> getGripperTeachingPendantParamFeedback() const
    {
        return StateSnapshot(arm_gripper_teaching_pendant_fb_);
    }

    /// 最近一次的单电机角度限制与最大速度反馈，反映最后查询的电机；
    /// 如需查看全部六个电机的汇总值，请使用 `getArmAllMotorAngleLimitMaxSpd()`。
    StateSnapshot<ArmMsgCurrentMotorAngleLimitMaxSpd> getArmCurrentMotorAngleLimitMaxSpd() const
    {
        return StateSnapshot(arm_current_motor_angle_limit_max_spd_);
    }

    /// 最近一次的单电机最大加速度反馈，反映最后查询的电机；
    /// 如需查看全部六个电机的汇总值，请使用 `getArmAllMotorMaxAccLimit()`。
    StateSnapshot<ArmMsgFeedbackCurrentMotorMaxAccLimit> getArmCurrentMotorMaxAccLimit() const
    {
        return StateSnapshot(arm_current_motor_max_acc_limit_);
    }

    /// 全部六个电机的角度/速度限制。机械臂会在 `connectPort()` 自动发送搜索查询后填充，
    /// 通常在打开端口后一秒内就绪。所有电机均回复后 `is_valid` 才为 true；
    /// 在此之前 `waitForMotorLimits()` 会持续重试。
    StateSnapshot<ArmMsgAllCurrentMotorAngleLimitMaxSpd> getArmAllMotorAngleLimitMaxSpd() const
    {
        return StateSnapshot(arm_all_motor_angle_limit_max_spd_);
    }

    /// 全部六个电机的最大加速度限制，生命周期和有效性规则同上。
    StateSnapshot<ArmMsgFeedbackAllCurrentMotorMaxAccLimit> getArmAllMotorMaxAccLimit() const
    {
        return StateSnapshot(arm_all_motor_max_acc_limit_);
    }

    /// 机械臂（或其他节点）回显的、最近一次在该 CAN 总线上发送的关节目标值。可用于确认
    /// 机械臂最后收到的命令，也可在主从遥操作配置中读取主臂发送的命令。
    StateSnapshot<ArmMsgJointValues> getArmJointCtrlMsgs() const { return StateSnapshot(arm_joint_ctrl_msgs_); }

    /// 总线上最近一次出现的夹爪命令回显，包括目标夹爪位置、力矩、状态码和置零标志。
    /// 可视为夹爪版本的 `getArmJointCtrlMsgs`。
    StateSnapshot<ArmMsgGripperCtrl> getArmGripperCtrlMsgs() const { return StateSnapshot(arm_gripper_ctrl_); }

    /// 总线上最近一次出现的运动模式命令（0x151 / "MotionCtrl_2"）回显。该值是机械臂
    /// *收到*的状态，可能与接口最后发送的命令不同；如需查看后者，请使用
    /// `getCommandedMotionCtrlState()`。
    StateSnapshot<ArmMsgMotionCtrl_2> getArmMotionCtrlCode151() const
    {
        return StateSnapshot(arm_motion_ctrl_code_151_);
    }

    /// 机械臂最新返回的指令响应确认（CAN ID `0x476`）。在执行置零、清除错误等一次性命令后
    /// 返回，包含所响应指令的索引以及成功标志。
    StateSnapshot<ArmMsgInstructionResponseConfig> getInstructionResponse() const
    {
        return StateSnapshot(arm_instruction_response_);
    }

    /// 机械臂响应固件版本查询时流式发送的原始固件信息字节。`piperInit()` / `connectPort()`
    /// 会自动发送一次查询，因此打开端口后几百毫秒内该缓冲区就会填充。
    /// 大多数场景应使用 `getFirmwareVersion()`；此原始接口仅用于检查数据。
    std::vector<uint8_t> getFirmwareData() const
    {
        std::lock_guard<std::mutex> lock(firmware_data_mutex_);
        return firmware_data_;
    }

    /// 解析后的固件版本字符串。该函数在流式固件数据中查找 `"S-V"` 标记，并返回其后的
    /// 8 字节标签，例如 `"S-V1.7-4"`。
    ///
    /// 在完整标签收到前返回空的 optional（例如在 `connectPort` 后前约 100 ms 内调用，
    /// 此时数据尚未到达）。如果需要在机械臂升级固件后重新查询，可调用
    /// `requestFirmwareVersion()` 丢弃之前的响应，稍后再读取本接口。
    std::optional<std::string> getFirmwareVersion() const;

    /// 当前用于 MIT 编解码的固件协议档位。
    PiperFirmwareProtocol firmwareProtocol() const { return firmware_protocol_; }

    /// 显式选择固件协议档位。应用在读取固件版本后、发送 MIT/MoveM 命令前调用。
    void setFirmwareProtocol(PiperFirmwareProtocol protocol);

    /// 根据已读取的固件标签自动选择协议档位。
    /// @return 版本标签尚未收到或无法识别时返回 false。
    bool configureFirmwareProtocolFromVersion();

    /// 返回当前固件协议下指定关节允许的 MIT 前馈力矩绝对值上限，单位 N*m。
    double mitTorqueLimit(std::size_t joint_index) const;

    /// 重新发送固件版本查询（CAN ID `0x4AF`）。响应会在随后几帧中逐步写入固件数据缓冲区，
    /// 可通过 `getFirmwareVersion()` 读取。通常无需调用，因为 `connectPort` 已自动发送过一次。
    bool requestFirmwareVersion();

    /// 根据最新实测关节角计算正运动学，返回基坐标系下各连杆的累计位姿
    /// （位置单位 mm，姿态单位度）。结果为 6 元素数组组成的向量，最后一项是末端位姿。
    ///
    /// @note 该函数按需基于 `getArmJointStates()` 计算；若关节反馈尚无效，则返回全零关节角的
    /// 正运动学结果，并向 stderr 输出警告。
    std::vector<std::array<double, 6>> getCalculatedFeedbackFK() const;

    /// 与 `getCalculatedFeedbackFK()` 类似，但使用总线上看到的 *命令目标* 关节角
    /// （`getArmJointCtrlMsgs()`）而非实测角度。适合对比机械臂被要求到达的位置与实际位置。
    std::vector<std::array<double, 6>> getCalculatedControlFK() const;

    /// 汇总健康状态快照，包含最新机械臂状态反馈及最近解析的 CAN 帧消息类型。
    /// 每解码一个反馈帧都会更新。
    StateSnapshot<PiperHealth> getArmHealth() const { return StateSnapshot(arm_health_); }

    /// CAN 端口当前已打开且接收线程正在运行时返回 true。该状态由 `connectPort()` 设置，
    /// 由 `disconnectPort()` 清除。它与 `isHealthy()` 不同，后者检查总线是否仍在持续接收反馈。
    bool isConnected() const { return connected_.load(std::memory_order_relaxed); }

    /// 机械臂健康快照同时满足有效（至少收到过一个反馈帧）和健康（最近一帧在约 1 秒内）时
    /// 返回 true。可用于快速判断“机械臂当前是否正在通信”。
    bool isHealthy() const { return arm_health_.isValid() && arm_health_.isHealthy(); }

    /// 每个关节电机的最新低速反馈均报告 `driver_enable_status=true` 时返回 true。
    /// 可在 `enableRobot()` 后确认关节是否真正使能。在每个关节至少收到一个低速反馈帧之前，
    /// 该函数返回 false。
    /// @note 不包含夹爪；夹爪状态请检查 `getGripperStates().value.foc_status.driver_enable_status`。
    bool isEnabled() const
    {
        auto lowspd_fb = getArmLowSpeedFeedbacks();
        if (lowspd_fb.is_valid)
        {
            const auto &fb = lowspd_fb.value;
            return std::all_of(
                fb.low_spd_feedbacks.begin(), fb.low_spd_feedbacks.end(),
                [](const ArmMsgFeedbackLowSpd &msg) { return msg.foc_status.driver_enable_status; }
            );
        }
        return false;
    }

    /// 访问全局 SDK 参数管理器（单例）。可用于读取或覆盖 SDK 使用的关节/夹爪限制值，
    /// 这些值也是构造函数中启用 `sdk_joint_limit` 或 `sdk_gripper_limit` 时使用的限制。
    PiperParamManager &getParameterManager() const { return PiperParamManager::instance(); }

    /// 使能机械臂：为六个关节电机和夹爪电机上电，并切换到闭环力矩控制。调用后，各关节应在
    /// 随后几帧低速反馈中开始报告 `driver_enable_status=true`；使能后，机械臂会抵抗重力保持
    /// 当前姿态，而不会下坠。
    ///
    /// @note 该函数 **不会** 启动夹爪的位置控制环。夹爪有自己的使能字段，位于夹爪控制消息中，
    /// 参见 `controlGripper()`。
    /// @note 发送电机使能/失能广播（CAN ID `0x471`，motor_num=7，enable=0x02）。
    /// @return CAN 发送成功时返回 true；不会阻塞等待确认。
    bool enableRobot();

    /// 失能机械臂：切断六个关节电机和夹爪电机的力矩。除非有物理支撑，否则机械臂会在重力作用
    /// 下坠落；调用前请托住腕部或将其放在支撑座上。
    ///
    /// @note 发送电机使能/失能广播（CAN ID `0x471`，motor_num=7，disable=0x01）。
    /// @return CAN 发送成功时返回 true；不会阻塞等待确认。
    bool disableRobot();

    // ---- 机械臂运动模式配置 ----------------------------------------------------------------
    //
    // 以下方法配置机械臂如何解释运动命令（位姿目标、关节目标等）。它们在总线上共用同一条
    // 配置消息（CAN ID `0x151`，协议中称为 "MotionCtrl_2"），该消息包含六个字段：
    //   - 控制来源（CAN、以太网、Wi-Fi 等）
    //   - 运动类型（关节空间、笛卡尔直线、圆弧、MIT 等）
    //   - 速度上限（关节最大速度的百分比）
    //   - MIT 模式开关
    //   - 离线轨迹路径点的保持时间
    //   - 实际安装方向
    //
    // 每次向机械臂发送都会覆盖全部六个字段。因此为安全地单独更新某个字段（避免仅修改运动类型
    // 却意外把速度重置为默认值），本类会私下缓存最近一次发送的完整状态。下面的细粒度设置函数
    // 会在加锁状态下修改缓存中的单个字段，再重发整条消息；`sendMotionCtrl2` 则是一次性设置
    // 全部字段的备用接口。

    /// 设置顶层控制来源，即机械臂从何处接收命令（CAN 总线、以太网、Wi-Fi 等）。
    /// 正常使用 SDK 时请使用 `CtrlMode::CanCmd`。
    ///
    /// 仅更新控制来源字段；运动类型、速度、MIT 模式、保持时间和安装方向保持上次发送的值。
    bool setCtrlMode(CtrlMode ctrl_mode);

    /// 设置后续运动命令的插补类型，例如关节空间、笛卡尔直线、圆弧、MIT 等。
    /// 在关节目标与末端位姿目标之间切换时使用。仅更新该字段，其他字段保持不变。
    bool setMoveMode(MoveMode move_mode);

    /// 设置速度上限，以各关节最大速度的百分比表示。可用于测试时降低机械臂速度，
    /// 或在生产环境中发送快速运动命令。
    ///
    /// @param percentage    取值范围 `[0, 100]`；超出范围的值会被限制为 100。
    bool setSpeedPercentage(uint8_t percentage);

    /// 切换 MIT 控制模式。标准 SDK 控制使用 `MitMode::PositionVelocity`；
    /// 计划使用 MIT（力矩/位置混合）关节命令时使用 `MitMode::MIT`。
    bool setMitMode(MitMode mit_mode);

    /// 设置离线轨迹各路径点的保持时间。仅当机械臂处于 `CtrlMode::OfflineTrajectory` 时有效，
    /// 其他模式下会被忽略。
    ///
    /// @param seconds   0-254 秒；255 是表示终止轨迹的特殊值。
    bool setResidenceTime(uint8_t seconds);

    /// 设置机械臂的实际安装方向（正装、左侧装、右侧装）。该设置用于校准重力补偿，
    /// 设置正确与否直接影响抗重力保持效果。通常只需在调试时设置一次。
    /// 需要固件 V1.5-2 或更高版本。
    bool setInstallationPos(InstallationPos installation_pos);

    /// 在单个 CAN 帧中一次性设置全部六个运动模式字段。需要原子地修改多个字段时使用；
    /// 否则优先使用上面的逐字段设置函数。该调用会完全替换缓存状态。
    ///
    /// @param ctrl_mode             顶层控制来源。正常使用 SDK 时请使用 `CtrlMode::CanCmd`。
    /// @param move_mode             后续运动命令的插补类型。
    /// @param move_spd_rate_ctrl    速度上限百分比，范围 `[0, 100]`（更高值会限制为 100）。
    /// @param mit_mode              MIT 模式开关。除非明确使用 MIT 控制，否则使用
    ///                              `MitMode::PositionVelocity`。
    /// @param residence_time        离线轨迹路径点保持时间，单位秒（0-254）；255 表示终止轨迹。
    /// @param installation_pos      实际安装方向，会影响重力补偿；`Invalid` 表示保持固件中原有设置。
    /// @return CAN 发送成功时返回 true。
    bool sendMotionCtrl2(
        CtrlMode ctrl_mode = CtrlMode::CanCmd, MoveMode move_mode = MoveMode::MoveJ, uint8_t move_spd_rate_ctrl = 50,
        MitMode mit_mode = MitMode::PositionVelocity, uint8_t residence_time = 0,
        InstallationPos installation_pos = InstallationPos::Invalid
    );

    /// 读回本接口最近一次 *发送* 的运动模式状态。它与 `getArmMotionCtrlCode151()` 不同，
    /// 后者返回总线上最近一次 *收到* 的状态（即机械臂当前的实际设置）。
    ArmMsgMotionCtrl_2 getCommandedMotionCtrlState() const;

    /// 配置本机械臂在主从（leader/follower，也称 master/slave）结构中的角色。同一 CAN 总线上的
    /// 两台机械臂可以配对：一台作为示教/主臂（重力补偿自由拖动，由人工手动移动），另一台作为
    /// 运动输出/从臂（力矩控制，跟随主臂运动）。
    ///
    /// 单臂配置几乎总是应使用 `LinkageConfig::MotionOutputArm`，也可使用 `setAsSlaveArm()` 快捷函数。
    ///
    /// 该设置保存在机械臂固件中，重启后仍然有效。
    ///
    /// @warning 将本机械臂从主臂模式切换出来后，必须 **重新上电**，运动命令才会重新生效。
    /// @note 发送主从模式配置消息（CAN ID `0x470`）。
    ///
    /// @param linkage_config    本机械臂的角色。正常 SDK 控制请使用 `MotionOutputArm`。
    /// @param feedback_offset   将本机械臂的反馈 CAN ID 偏移到其他范围。用于双臂系统，
    ///                          避免两台机械臂在总线上冲突。单臂时保持 `None`。
    /// @param ctrl_offset       同上，用于本机械臂的控制 CAN ID。单臂时保持 `None`。
    /// @param linkage_offset    同上，用于联动模式控制目标。单臂时保持 `None`。
    /// @return CAN 发送成功时返回 true。
    bool setMasterSlaveConfig(
        LinkageConfig linkage_config, CanIdOffset feedback_offset = CanIdOffset::None,
        CanIdOffset ctrl_offset = CanIdOffset::None, CanIdOffset linkage_offset = CanIdOffset::None
    );

    /// 将本机械臂配置为主臂/示教臂。机械臂会进入重力补偿自由拖动模式（可用手移动），
    /// 并在总线上广播自身状态，但忽略所有运动命令。适用于将本机械臂作为另一台机械臂的
    /// 遥操作输入设备。
    ///
    /// @warning 调用后，运动命令会被静默忽略；必须通过 `setAsSlaveArm()` 重新配置为从臂
    /// **并重新上电** 后才会恢复。该设置会持久保存。
    /// @return CAN 发送成功时返回 true。
    bool setAsMasterArm() { return setMasterSlaveConfig(LinkageConfig::TeachingInputArm); }

    /// 将本机械臂配置为从臂/运动输出臂。正常 SDK 控制应使用该模式：关节进入力矩控制，
    /// 机械臂接受位姿、关节和夹爪命令，同时继续发布状态反馈。
    ///
    /// @warning 如果机械臂之前处于主臂模式，调用本函数后必须 **重新上电**，命令才会生效。
    /// @return CAN 发送成功时返回 true。
    bool setAsSlaveArm() { return setMasterSlaveConfig(LinkageConfig::MotionOutputArm); }

    /// 以最大力矩限制控制夹爪到达目标位置。首次发送 `Enable` 可启动位置控制环；
    /// 后续使用 `status_code = Enable` 的帧只更新目标值，不改变使能状态。
    /// 如需停止控制环，请显式发送 `Disable`。
    ///
    /// @note 每次上电后，夹爪固件在至少完成一次置零前会忽略 `grippers_angle`。
    /// 如果夹爪尚未回零（可检查 `getGripperStates().value.foc_status.homing_status`），
    /// 请先调用 `setGripperZero()`。
    ///
    /// @param grippers_angle    目标夹爪行程，单位为微米（0.001 mm），例如 30000 表示 30 mm。
    /// @param grippers_effort   最大夹爪力，单位为 0.001 N，范围 0-5000（即 0-5 N）。
    /// @param status_code       夹爪使能/失能及清除错误命令，默认 `Enable`。
    /// @return CAN 发送成功时返回 true。
    bool controlGripper(
        int32_t grippers_angle = 0, uint16_t grippers_effort = 1000,
        GripperStatusCode status_code = GripperStatusCode::Enable
    );

    /// 将夹爪当前位置锁存为零点参考。每次上电后至少需要执行一次，否则 `controlGripper()`
    /// 不会真正驱动夹爪；固件在执行置零前会阻止位置命令。调用前请先将夹爪摆到期望的零点位置
    /// （通常是完全闭合）。
    ///
    /// 这是一次性命令：发送一次后，即可在循环中继续调用 `controlGripper()`。
    /// @return CAN 发送成功时返回 true。
    bool setGripperZero();

    /// 向下达六个关节的目标角度。机械臂将目标拆分到三个 CAN 帧（关节 1+2、3+4、5+6），
    /// 本函数会依次发送这三帧。
    ///
    /// 请配合 `setMoveMode(MoveMode::MoveJ)`（或在启动时调用一次 `sendMotionCtrl2(...)`）使用；
    /// 机械臂会用关节空间插补器移动到各目标值。与夹爪类似，只有运动模式设置为 `CanCmd` 时，
    /// 机械臂才会执行这些命令，参见上文的运动模式部分。
    ///
    /// @param joint_1_millideg  关节 1 目标值，单位 0.001 度（例如 30000 表示 30 度）。
    /// @param joint_2_millideg  关节 2 目标值，单位 0.001 度。
    /// @param joint_3_millideg  关节 3 目标值，单位 0.001 度。
    /// @param joint_4_millideg  关节 4 目标值，单位 0.001 度。
    /// @param joint_5_millideg  关节 5 目标值，单位 0.001 度。
    /// @param joint_6_millideg  关节 6 目标值，单位 0.001 度。
    /// @return 三个 CAN 帧均发送成功时返回 true。
    bool controlJoints(
        int32_t joint_1_millideg, int32_t joint_2_millideg, int32_t joint_3_millideg, int32_t joint_4_millideg,
        int32_t joint_5_millideg, int32_t joint_6_millideg
    );

    /// 下达笛卡尔空间末端位姿目标。目标会拆分到三个 CAN 帧（X+Y、Z+RX、RY+RZ）。
    /// 请配合 `setMoveMode(MoveMode::MoveP)`（点到点）、`MoveMode::MoveL`（直线）
    /// 或 `MoveMode::MoveC`（圆弧，需要依次调用
    /// `moveCAxisUpdate(StartPoint/MidPoint/EndPoint)`）使用。
    ///
    /// @param x_um   目标 X，单位 0.001 mm。
    /// @param y_um   目标 Y，单位 0.001 mm。
    /// @param z_um   目标 Z，单位 0.001 mm。
    /// @param rx_md  绕 X 轴旋转角，单位 0.001 度。
    /// @param ry_md  绕 Y 轴旋转角，单位 0.001 度。
    /// @param rz_md  绕 Z 轴旋转角，单位 0.001 度。
    /// @return 三个 CAN 帧均发送成功时返回 true。
    bool controlEndPose(int32_t x_um, int32_t y_um, int32_t z_um, int32_t rx_md, int32_t ry_md, int32_t rz_md);

    /// 单关节 MIT 控制，发送对应关节的 MIT 命令帧。请配合 `setMitMode(MitMode::MIT)`
    /// 和 `setMoveMode(MoveMode::MoveM)` 使用。所有标量输入均为物理单位下的浮点数，
    /// 编码器会在内部转换为协议使用的压缩定点表示。
    ///
    /// @param motor_num   关节索引，范围 1-6。
    /// @param pos_rad     目标位置，单位弧度，范围 [-12.5, 12.5]。
    /// @param vel         目标速度，范围 [-45.0, 45.0]。
    /// @param kp          位置误差增益，参考值 10.0，范围 [0.0, 500.0]。
    /// @param kd          速度误差增益，参考值 0.8，范围 [-5.0, 5.0]。
    /// @param torque      前馈力矩，单位 N*m。物理上限取决于已选择的固件协议：
    ///                    DEFAULT 为 `8*b*c`，V183 为 `8*c`，V188/V189 为 `16*c`。
    ///                    超出范围时由底层限幅。
    /// @return CAN 发送成功时返回 true；motor_num 超出范围时返回 false。
    bool controlJointMit(uint8_t motor_num, double pos_rad, double vel, double kp, double kd, double torque);

    // ---- 安全 / 模式命令（CAN ID 0x150 -- "MotionCtrl_1"） ------------------------------------

    /// 发送 0x150 运动控制 1 消息，在单个帧中包含急停、轨迹控制和拖动示教控制。
    /// 常见的单一用途调用可直接使用下方的 `emergencyStop()` 和 `resetPiper()` 便捷函数。
    bool sendMotionCtrl1(
        EmergencyStop emergency_stop = EmergencyStop::NoOp, TrackCtrl track_ctrl = TrackCtrl::Disable,
        DragTeachCtrl drag_teach_ctrl = DragTeachCtrl::Disable
    );

    /// 触发急停，或从之前的急停状态恢复。
    /// @warning `EmergencyStop::Stop` 会立即切断力矩，机械臂将在重力作用下坠落。
    bool emergencyStop(EmergencyStop mode = EmergencyStop::Stop);

    /// 复位机械臂：立即切断所有关节电源（机械臂会在重力作用下坠落），并清除全部错误和内部状态
    /// 标志。相当于在软件中执行一次重新上电。复位后需要重新调用 `enableRobot()` 并重新设置运动模式。
    bool resetPiper();

    // ---- 圆弧轨迹坐标点更新 ----------------------------------------------------------------

    /// 更新 MoveC 模式的轨迹坐标点。调用 `setMoveMode(MoveMode::MoveC)` 后，用该函数定义圆弧
    /// 路径的三个点：先发送 `controlEndPose(StartXYZ...)`，再调用
    /// `moveCAxisUpdate(StartPoint)`，然后依次发送中间点和终点。机械臂会基于这三个点插补圆弧。
    bool moveCAxisUpdate(MoveCInstructionPoint point);

    // ---- 单电机使能/失能 ------------------------------------------------------------------

    /// 使能指定电机。传入 `MotorIndex::AllJoints`（默认值）可广播使能，等效于 `enableRobot()`。
    bool enableMotor(MotorIndex motor = MotorIndex::AllJoints);

    /// 失能指定电机。传入 `MotorIndex::AllJoints`（默认值）可广播失能，等效于 `disableRobot()`。
    /// 电机对应的关节会在重力作用下坠落。
    bool disableMotor(MotorIndex motor = MotorIndex::AllJoints);

    // ---- 关节配置（CAN ID 0x475） -----------------------------------------------------------

    /// 发送 0x475 关节配置消息，可任意组合以下操作：将当前位置设为零点、配置最大加速度、
    /// 清除关节错误。
    ///
    /// @param motor              目标关节电机（1-6 或 AllJoints）。
    /// @param set_zero           将当前位置锁存为该关节的零点参考。
    /// @param acc_effective      为 `Apply` 时提交 `max_joint_acc`；否则忽略该字段。
    /// @param max_joint_acc      最大关节加速度，单位 0.01 rad/s^2，范围 0-500。
    ///                           使用 0x7FFF 表示保持原值不变（固件 V1.5-2+）。
    /// @param clear_error        清除已锁存的关节错误码。
    bool sendJointConfig(
        MotorIndex motor, ConfigEffective set_zero, ConfigEffective acc_effective, uint16_t max_joint_acc,
        ConfigEffective clear_error
    );

    /// 便捷函数：将当前位置锁存为指定关节的零点参考。
    bool setJointAsCurrentZero(MotorIndex motor);

    /// 便捷函数：仅设置单个关节的最大加速度，不改变置零或错误状态。
    /// @param max_joint_acc      最大关节加速度，单位 0.01 rad/s^2，范围 0-500（即 0-5 rad/s^2）。
    bool setJointMaxAcc(MotorIndex motor, uint16_t max_joint_acc);

    /// 便捷函数：清除单个关节已锁存的错误码。
    bool clearJointError(MotorIndex motor);

    // ---- 电机角度/速度限制（CAN ID 0x474） --------------------------------------------------

    /// 在单个帧中设置单电机角度限制和最大关节速度。任一字段使用 0x7FFF 表示保持原值
    /// （固件 V1.5-2+）。
    /// @param motor              关节电机（1-6）。
    /// @param max_angle_01deg    最大角度限制，单位 0.1 度。
    /// @param min_angle_01deg    最小角度限制，单位 0.1 度。
    /// @param max_spd_001rad     最大关节速度，单位 0.001 rad/s，范围 0-3000。
    bool setMotorAngleLimitsMaxSpeed(
        MotorIndex motor, int16_t max_angle_01deg, int16_t min_angle_01deg, int16_t max_spd_001rad
    );

    /// 便捷函数：仅设置单个电机的最大关节速度。
    bool setMotorMaxSpeed(MotorIndex motor, int16_t max_spd_001rad);

    // ---- 末端速度/加速度（CAN ID 0x479） ----------------------------------------------------

    /// 设置末端速度/加速度限制。
    /// @param max_linear_vel_001m_per_s     最大线速度，单位 0.001 m/s。
    /// @param max_angular_vel_001rad_per_s  最大角速度，单位 0.001 rad/s。
    /// @param max_linear_acc_001m_per_s2    最大线加速度，单位 0.001 m/s^2。
    /// @param max_angular_acc_001rad_per_s2 最大角加速度，单位 0.001 rad/s^2。
    bool setEndVelAccLimits(
        int16_t max_linear_vel_001m_per_s, int16_t max_angular_vel_001rad_per_s, int16_t max_linear_acc_001m_per_s2,
        int16_t max_angular_acc_001rad_per_s2
    );

    // ---- 碰撞保护（CAN ID 0x47A） -----------------------------------------------------------

    /// 设置各关节的碰撞保护灵敏度。
    /// @param j1..j6  每个关节的等级为 0-8。0 表示关闭该关节的碰撞检测；数值越大越敏感。
    bool setCrashProtectionLevels(uint8_t j1, uint8_t j2, uint8_t j3, uint8_t j4, uint8_t j5, uint8_t j6);

    // ---- 参数查询/配置（CAN ID 0x477） ------------------------------------------------------

    /// 多用途查询/配置消息。不同字段组合会触发不同的固件行为，各枚举值的具体作用请参考其定义。
    bool sendArmParamEnquiryAndConfig(
        ParamEnquiry param_enquiry = ParamEnquiry::None, ParamSetting param_setting = ParamSetting::None,
        PeriodicFeedback48x periodic_feedback = PeriodicFeedback48x::None,
        ConfigEffective end_load_effective = ConfigEffective::NoChange, EndLoad set_end_load = EndLoad::Invalid
    );

    // ---- 夹爪示教器配置（CAN ID 0x47D） -----------------------------------------------------

    /// 配置可选的示教器夹爪附件。需要固件 V1.5-2 或更高版本。
    /// @param teaching_range_per  行程范围系数，范围 [100, 200]%。
    /// @param max_range_mm        最大控制行程限制，单位 mm。文档列出的取值为 0、70、100。
    /// @param teaching_friction   拖动示教摩擦系数，范围 [1, 10]。
    bool setGripperTeachingPendantParam(
        uint8_t teaching_range_per = 100, uint8_t max_range_mm = 70, uint8_t teaching_friction = 1
    );

    // ---- 请求主臂回零（CAN ID 0x191） -------------------------------------------------------

    /// 发送主臂“回零”请求。需要固件 V1.7-4 或更高版本。用于双臂主从配置；
    /// 单臂从模式下该命令无效。
    bool requestMasterArmMoveToHome(MasterArmHomeMode mode);

private:
    /// 返回高精度系统时钟时间戳，单位秒。
    static double getCurrentTime()
    {
        using namespace std::chrono;
        return duration<double>(high_resolution_clock::now().time_since_epoch()).count();
    }

    /// 解析原始 CAN 帧，并更新所有 `TimedFreqState<>` 成员。
    void parseCANFrame(const struct can_frame &, double timestamp);

    /// 查询所有关节电机的角度/速度限制和加速度限制。
    /// @return 所有查询帧均发送成功时返回 true。
    bool searchAllMotorLimits();

    /// 编码并发送一条逻辑 Piper 消息。
    /// @return 仅当接口已连接、编码成功且发送成功时返回 true。
    bool sendPiperMsg(const PiperMessage &msg);

    /// 清空固件信息缓冲区并发送固件版本查询。
    /// @return CAN 发送成功时返回 true。
    bool sendFirmwareQuery();

    std::string can_name_;                       ///< SocketCAN 接口名称（测试注入传输时可为空）。
    std::unique_ptr<PiperParserBase> parser_;    ///< 总线协议编解码器。
    std::unique_ptr<PiperForwardKinematics> fk_; ///< 正运动学计算器。
    std::unique_ptr<StdCanInterface> arm_can_;   ///< 由本接口管理的 CAN 传输对象。

    bool sdk_joint_limit_{false};   ///< 将收到的关节值限制到配置范围内。
    bool sdk_gripper_limit_{false}; ///< 将收到的夹爪值限制到配置范围内。
    PiperFirmwareProtocol firmware_protocol_{PiperFirmwareProtocol::Default};

    std::atomic<bool> connected_{false}; ///< `connectPort()` 成功后为 true。

    std::thread read_thread_;             ///< 后台 CAN 接收线程。
    std::atomic<bool> stop_read_{false};  ///< `read_thread_` 的协作停止标志。

    TimedFreqState<ArmMsgFeedbackStatus> arm_status_;
    TimedFreqState<ArmMsgEndPose> arm_end_pose_;
    TimedFreqState<ArmMsgJointValues> arm_joint_states_;
    TimedFreqState<ArmMsgFeedbackGripper> arm_gripper_msgs_;
    TimedFreqState<ArmMsgFeedbackHighSpdArray> arm_high_spd_fb_;
    TimedFreqState<ArmMsgFeedbackLowSpdArray> arm_low_spd_fb_;
    TimedFreqState<ArmMsgCurrentEndVelAccParam> arm_current_end_vel_acc_;
    TimedFreqState<ArmMsgCrashProtectionRatingConfig> arm_crash_protection_rating_fb_;
    TimedFreqState<ArmMsgGripperTeachingPendantParam> arm_gripper_teaching_pendant_fb_;
    TimedFreqState<ArmMsgCurrentMotorAngleLimitMaxSpd> arm_current_motor_angle_limit_max_spd_;
    TimedFreqState<ArmMsgFeedbackCurrentMotorMaxAccLimit> arm_current_motor_max_acc_limit_;
    TimedFreqState<ArmMsgAllCurrentMotorAngleLimitMaxSpd> arm_all_motor_angle_limit_max_spd_;
    TimedFreqState<ArmMsgFeedbackAllCurrentMotorMaxAccLimit> arm_all_motor_max_acc_limit_;
    TimedFreqState<ArmMsgJointValues> arm_joint_ctrl_msgs_;
    TimedFreqState<ArmMsgGripperCtrl> arm_gripper_ctrl_;
    TimedFreqState<ArmMsgMotionCtrl_2> arm_motion_ctrl_code_151_;
    TimedFreqState<ArmMsgInstructionResponseConfig> arm_instruction_response_;
    TimedFreqState<PiperHealth> arm_health_;

    std::vector<uint8_t> firmware_data_;        ///< 累计收到的固件信息响应字节。
    mutable std::mutex firmware_data_mutex_;    ///< 在接收线程和调用线程之间保护 `firmware_data_`。

    // 最近一次下发的 0x151 状态发送缓存。细粒度设置函数会在该互斥量保护下修改单个字段，
    // 然后重发整条消息。初始值采用结构体默认值
    // （CanCmd / MoveJ / 50% / PositionVelocity / 0 / Invalid）。
    mutable std::mutex ctrl_151_tx_mutex_; ///< 保护缓存的 0x151 发送状态。
    ArmMsgMotionCtrl_2 ctrl_151_tx_;       ///< 最近一次发送给机械臂的完整运动模式数据。

    // 在整个多帧命令期间持有，防止两个调用方的帧交错，拼成机械臂从未完整收到的目标值。
    std::mutex multipart_tx_mutex_; ///< 串行化多帧运动命令，防止不同调用方交错发送。

    /// 发送缓存的 0x151 消息；调用方必须持有 `ctrl_151_tx_mutex_`。
    bool sendCommandedMotionCtrlLocked();

    /// 清空所有缓存的反馈/回显值以及固件缓冲区。
    void resetStates();

    /// 根据反馈关节角重新计算正运动学并保存结果。
    void updateFeedbackFK();

    /// 根据命令目标位姿重新计算正运动学并保存结果。
    void updateCtrlFK();

    // 内部辅助线程
    /// 阻塞接收 CAN 数据，直到收到停止请求或套接字关闭。
    void readLoop();

    /// 监控反馈数据新鲜度并报告连接丢失（预留辅助函数）。
    void monitorLoop();
};

} // piper_cpp 命名空间
