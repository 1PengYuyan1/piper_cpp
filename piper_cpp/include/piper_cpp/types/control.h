#pragma once
#include <array>
#include <cstdint>
#include <sstream>
#include <string>

namespace piper_cpp
{

/// 机械臂接收运动命令的来源。正常使用 SDK 时请使用 `CanCmd`；其他取值分别用于 AgileX 的
/// 高层以太网/Wi-Fi 控制栈以及离线轨迹回放。
enum class CtrlMode : uint8_t
{
    Standby = 0x00,           ///< 待机；机械臂在退出待机前会忽略运动命令。
    CanCmd = 0x01,            ///< CAN 命令控制，直接使用 SDK 时的默认模式。
    Ethernet = 0x03,          ///< 以太网控制（由 AgileX 控制栈处理，不由本 SDK 处理）。
    WiFi = 0x04,              ///< Wi-Fi 控制（由 AgileX 控制栈处理，不由本 SDK 处理）。
    OfflineTrajectory = 0x07, ///< 回放预先存储在机械臂中的轨迹。
};

/// 后续运动命令使用的插补类型。发送关节目标时选择 `MoveJ`；发送末端位姿目标时选择
/// `MoveL`/`MoveP` 等。
enum class MoveMode : uint8_t
{
    MoveP = 0x00,   ///< 笛卡尔空间点到点运动。
    MoveJ = 0x01,   ///< 关节空间插补，配合关节目标使用。
    MoveL = 0x02,   ///< 笛卡尔直线运动，配合末端位姿目标使用。
    MoveC = 0x03,   ///< 笛卡尔圆弧运动。
    MoveM = 0x04,   ///< MIT 力矩/位置混合模式，需要固件 V1.5-2 或更高版本。
    MoveCPV = 0x05, ///< 连续位置与速度控制，需要固件 V1.8-1 或更高版本。
};

/// MIT 控制模式开关。标准 SDK 控制请保持 `PositionVelocity`；仅当计划发送 MIT
/// （关节力矩 + 位置）命令时才切换为 `MIT`。
enum class MitMode : uint8_t
{
    PositionVelocity = 0x00, ///< 标准位置-速度控制（默认）。
    MIT = 0xAD,              ///< MIT 力矩/位置混合控制。
    Invalid = 0xFF,          ///< 哨兵值，请勿发送。
};

/// 机械臂在空间中的实际安装方向。该设置用于校准重力补偿，设置正确与否直接影响机械臂保持姿态的
/// 能力。通常只需在调试时设置一次。需要固件 V1.5-2 或更高版本。
enum class InstallationPos : uint8_t
{
    Invalid = 0x00,           ///< 哨兵值，固件会拒绝；可作为“保持当前设置”的占位值。
    HorizontalUpright = 0x01, ///< 正装于水平面，线缆朝向后方。
    SideMountLeft = 0x02,     ///< 左侧安装。
    SideMountRight = 0x03,    ///< 右侧安装。
};

/// 在主从（leader/follower，也称 master/slave）配置中，本机械臂承担的角色。
/// 单臂使用时几乎总是应选择 `MotionOutputArm`。
enum class LinkageConfig : uint8_t
{
    Invalid = 0x00, ///< 空操作。
    TeachingInputArm =
        0xFA, ///< 主臂/示教臂：重力补偿自由拖动，广播自身状态，但忽略运动命令。
    MotionOutputArm = 0xFC, ///< 从臂/运动输出臂：力矩控制，接受运动命令。正常 SDK 控制应使用该模式。
};

/// 双臂配置（同一 CAN 总线上有两台机械臂）中，将本机械臂的 CAN ID 偏移到不同范围，
/// 避免两台机械臂冲突。单臂配置中始终使用 `None`。
enum class CanIdOffset : uint8_t
{
    None = 0x00,     ///< 不偏移/恢复默认值。
    ShiftToB = 0x10, ///< 将基础 ID 偏移到 "B" 范围。
    ShiftToC = 0x20, ///< 将基础 ID 偏移到 "C" 范围。
};

/// 夹爪使能/失能及清除错误命令，每个夹爪控制帧都会发送。
/// 发送一次 `Enable` 可启动位置控制环，之后按需发送位置命令；显式发送 `Disable` 会再次停止控制环。
enum class GripperStatusCode : uint8_t
{
    Disable = 0x00, ///< 失能夹爪，位置控制环停止，下发角度不再生效。
    Enable = 0x01,  ///< 使能夹爪位置控制环。
    DisableAndClearError = 0x02, ///< 失能并清除已锁存的错误。
    EnableAndClearError = 0x03,  ///< 使能并清除已锁存的错误。
};

/// 夹爪的一次性“将当前夹爪位置设为零点参考”命令。
/// @note 每次上电后至少需要执行一次，夹爪才会响应位置命令；在此之前，夹爪反馈中的
/// `homing_status` 位保持清零，固件会忽略下发角度。请使用
/// `PiperInterfaceV2::setGripperZero()`，不要直接修改该字段。
enum class GripperSetZero : uint8_t
{
    NoOp = 0x00,    ///< 空操作；常规周期帧使用该值。
    SetZero = 0xAE, ///< 将当前夹爪位置锁存为零点参考。
};

/// 0x150 消息中的急停/恢复命令。
enum class EmergencyStop : uint8_t
{
    NoOp = 0x00,   ///< 空操作。
    Stop = 0x01,   ///< 触发急停，机械臂立即切断力矩。
    Resume = 0x02, ///< 从之前的急停状态恢复。
};

/// 0x150 消息中的轨迹控制子命令。
enum class TrackCtrl : uint8_t
{
    Disable = 0x00,             ///< 禁用轨迹控制。
    PausePlan = 0x01,           ///< 暂停当前规划的轨迹。
    ContinueTrajectory = 0x02,  ///< 继续执行当前轨迹。
    ClearCurrent = 0x03,        ///< 清除当前轨迹。
    ClearAll = 0x04,            ///< 清除所有已存储的轨迹。
    GetCurrentPlanned = 0x05,   ///< 请求获取当前规划的轨迹。
    Terminate = 0x06,           ///< 终止执行。
    StartTransmission = 0x07,   ///< 开始传输轨迹。
    EndTransmission = 0x08,     ///< 结束轨迹传输。
};

/// 0x150 消息中的拖动示教子命令。
enum class DragTeachCtrl : uint8_t
{
    Disable = 0x00,            ///< 禁用拖动示教。
    StartRecord = 0x01,        ///< 进入拖动示教模式并开始记录轨迹。
    EndRecord = 0x02,          ///< 结束记录并退出拖动示教模式。
    Replay = 0x03,             ///< 回放已记录的轨迹。
    Pause = 0x04,              ///< 暂停回放。
    Continue = 0x05,           ///< 暂停后继续回放。
    Terminate = 0x06,          ///< 终止回放。
    MoveToTrajectoryStart = 0x07, ///< 将机械臂移动到已记录轨迹的起点。
};

/// MoveC（圆弧轨迹）的坐标点序号。将机械臂切换到 MoveC 模式后，依次发送三组末端位姿命令，
/// 并分别配合 `StartPoint` / `MidPoint` / `EndPoint` 来定义圆弧。
enum class MoveCInstructionPoint : uint8_t
{
    Invalid = 0x00,
    StartPoint = 0x01,
    MidPoint = 0x02,
    EndPoint = 0x03,
};

/// 电机使能/失能、关节配置等消息使用的电机索引。
/// 1-6 表示单个关节电机；7（或 0xFF）表示广播/“所有电机”。
enum class MotorIndex : uint8_t
{
    Joint1 = 0x01,
    Joint2 = 0x02,
    Joint3 = 0x03,
    Joint4 = 0x04,
    Joint5 = 0x05,
    Joint6 = 0x06,
    AllJoints = 0x07,
    Broadcast = 0xFF,
};

/// 0x477 消息中的参数查询子命令，会触发对应反馈 ID 上的一次性响应。
enum class ParamEnquiry : uint8_t
{
    None = 0x00,
    EndVelAcc = 0x01,                ///< 在 0x478 上响应：末端速度/加速度限制。
    CrashProtectionLevel = 0x02,     ///< 在 0x47B 上响应：各关节碰撞保护等级。
    CurrentTrajectoryIndex = 0x03,   ///< 当前轨迹索引。
    GripperTeachingPendantParam = 0x04, ///< 在 0x47E 上响应：夹爪/示教器参数（固件 V1.5-2+）。
};

/// 0x477 消息中的参数设置子命令。
enum class ParamSetting : uint8_t
{
    None = 0x00,
    EndVelAccToInitial = 0x01,        ///< 将末端速度/加速度重置为初始值。
    JointLimitsAndMaxSpdAndAccToDefault = 0x02, ///< 将关节限制、最大速度和最大加速度重置为默认值。
};

/// 通过 0x477 命令控制 0x48x 消息族的周期反馈使能/失能。
enum class PeriodicFeedback48x : uint8_t
{
    None = 0x00,
    Disable = 0x01,
    Enable = 0x02,
};

/// 0x477 命令中的末端负载设置。
enum class EndLoad : uint8_t
{
    NoLoad = 0x00,
    HalfLoad = 0x01,
    FullLoad = 0x02,
    Invalid = 0x03,
};

/// 主臂回零请求命令（`0x191`）的模式。需要固件 V1.7-4 或更高版本。
enum class MasterArmHomeMode : uint8_t
{
    RestoreMasterSlaveMode = 0,     ///< 恢复正常主从运行。
    MasterArmReturnToZero = 1,      ///< 仅主臂回零。
    BothMasterAndSlaveReturnToZero = 2, ///< 主臂和从臂均回零。
};

/// 多条配置消息使用的“生效”标志：0x00 表示“不修改”，0xAE 表示“应用该字段值”。
/// 使用强类型枚举封装，使 API 具有类似 `bool` 的语义，同时避免与 `uint8_t` 枚举类线上字节混淆。
enum class ConfigEffective : uint8_t
{
    NoChange = 0x00,
    Apply = 0xAE,
};

} // piper_cpp 命名空间

/// MoveC（圆弧轨迹）坐标点更新载荷。封装 MoveC 模式下每次调用 `controlEndPose()` 后发送的
/// 起点/中间点/终点指令。
struct ArmMsgCircularPatternCoordNumUpdateCtrl
{
    uint8_t instruction_num = 0; ///< 序号，参见 `MoveCInstructionPoint`。

    /// 将 MoveC 坐标点指令格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgCircularPatternCoordNumUpdateCtrl(\n"
            << "  instruction_num: " << int(instruction_num) << "\n"
            << ")";
        return oss.str();
    }
};

/// 夹爪命令载荷（CAN ID 0x159），夹爪控制环每个周期都会发送。
struct ArmMsgGripperCtrl
{
    int32_t grippers_angle = 0;  ///< 目标夹爪行程，单位 0.001 mm。
    uint16_t grippers_effort = 0; ///< 最大夹爪力，单位 0.001 N，范围 0-5000；旧文档曾标为 0.001 N*m。
    uint8_t status_code = 0;      ///< 使能/失能及清除错误命令，参见 `GripperStatusCode`。
    uint8_t set_zero = 0;         ///< 一次性置零标志，参见 `GripperSetZero`。

    /// 将夹爪命令数据格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgGripperCtrl(\n"
            << "  grippers_angle: " << grippers_angle << " (" << grippers_angle * 0.001 << " deg),\n"
            << "  grippers_effort: " << grippers_effort << " (" << grippers_effort * 0.001 << " N),\n"
            << "  status_code: " << int(status_code) << ",\n"
            << "  set_zero: " << int(set_zero) << "\n"
            << ")";
        return oss.str();
    }
};

/// 关节配置载荷（CAN ID 0x475），在单个帧中组合单关节置零、最大加速度配置和错误清除。
/// 在“生效”/“设置”标志上使用 `ConfigEffective::Apply`（`0xAE`），表示本帧执行对应操作。
struct ArmMsgJointConfig
{
    uint8_t joint_motor_num = 7;                       ///< 电机索引 1-6，7 表示所有电机。
    uint8_t set_motor_current_pos_as_zero = 0;         ///< 为 0xAE 时将当前关节位置锁存为零点。
    uint8_t acc_param_config_is_effective_or_not = 0;  ///< 为 0xAE 时应用下方的 `max_joint_acc` 字段。
    uint16_t max_joint_acc = 500;                      ///< 最大关节加速度，单位 0.01 rad/s^2；0x7FFF 表示保持不变。
    uint8_t clear_joint_err = 0;                       ///< 为 0xAE 时清除该关节已锁存的错误码。
    uint8_t reserved6 = 0;                             ///< 线上第 6 个字节（保留）。
    uint8_t reserved7 = 0;                             ///< 线上第 7 个字节（保留）。

    /// 将关节配置数据格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgJointConfig(\n"
            << "  joint_motor_num: " << int(joint_motor_num) << ",\n"
            << "  set_motor_current_pos_as_zero: " << int(set_motor_current_pos_as_zero) << ",\n"
            << "  acc_param_config_is_effective_or_not: " << int(acc_param_config_is_effective_or_not) << ",\n"
            << "  max_joint_acc: " << max_joint_acc << " (" << (max_joint_acc * 0.01) << " rad/s^2),\n"
            << "  clear_joint_err: " << int(clear_joint_err) << "\n"
            << ")";
        return oss.str();
    }
};

/// 单关节 MIT 控制载荷（CAN ID 0x15A-0x15F）。字段是协议定点表示下预先打包的整数；
/// 若希望直接发送物理量浮点数，请使用 `PiperInterfaceV2::controlJointMit()`，由辅助函数完成
/// 浮点数到无符号整数的映射。
struct ArmMsgJointMitCtrl
{
    uint16_t pos_ref = 0; ///< 位置参考值（16 位打包，无符号映射范围 [-12.5, 12.5] rad）。
    uint16_t vel_ref = 0; ///< 速度参考值（12 位打包，映射范围 [-45, 45]）。
    uint16_t kp = 10;     ///< 位置误差增益（12 位打包，映射范围 [0, 500]）。
    uint16_t kd = 0;      ///< 速度误差增益（12 位打包，映射范围 [-5, 5]）。
    uint16_t t_ref = 0;   ///< 前馈力矩线上值：DEFAULT/V183 为 8 位，V188/V189 为 12 位。
    uint8_t crc = 0;      ///< 可选 CRC 字节（取决于固件；未使用时为 0）。

    /// 将打包的 MIT 控制字段格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgJointMitCtrl(\n"
            << "  pos_ref: " << pos_ref << ",\n"
            << "  vel_ref: " << vel_ref << ",\n"
            << "  kp: " << kp << ",\n"
            << "  kd: " << kd << ",\n"
            << "  t_ref: " << t_ref << ",\n"
            << "  crc: " << int(crc) << "\n"
            << ")";
        return oss.str();
    }
};

/// 六个关节的 MIT 命令帧汇总。每个帧在总线上独立发送；该结构仅用于打包数据，
/// 便于调用方组合多关节 MIT 命令。
struct ArmMsgAllJointMitCtrl
{
    static constexpr size_t num_joints = 6;
    std::array<ArmMsgJointMitCtrl, num_joints> motors; ///< 每个关节一条 MIT 命令，索引 0..5。

    /// 将六个打包的 MIT 控制数据格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        for (size_t i = 0; i < num_joints; ++i)
            oss << "Joint " << (i + 1) << ": " << motors[i].toString() << "\n";
        return oss.str();
    }
};

/// 主从（leader/follower，master/slave）模式配置载荷（CAN ID 0x470）。
struct ArmMsgMasterSlaveModeConfig
{
    uint8_t linkage_config = 0;  ///< 本机械臂的角色，参见 `LinkageConfig`。
    uint8_t feedback_offset = 0; ///< 反馈 CAN ID 偏移，参见 `CanIdOffset`；单臂使用 0。
    uint8_t ctrl_offset = 0;     ///< 控制 CAN ID 偏移，参见 `CanIdOffset`；单臂使用 0。
    uint8_t linkage_offset = 0;  ///< 联动模式目标 CAN ID 偏移；单臂使用 0。

    /// 将主从臂配置格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgMasterSlaveModeConfig(\n"
            << "  linkage_config: " << int(linkage_config) << ",\n"
            << "  feedback_offset: " << int(feedback_offset) << ",\n"
            << "  ctrl_offset: " << int(ctrl_offset) << ",\n"
            << "  linkage_offset: " << int(linkage_offset) << "\n"
            << ")";
        return oss.str();
    }
};

/// 运动控制 1 载荷（CAN ID 0x150），组合急停、轨迹控制和拖动示教字段。
/// 大多数用户通过 `emergencyStop()` / `resetPiper()` 间接使用。
struct ArmMsgMotionCtrl_1
{
    uint8_t emergency_stop = 0;   ///< 急停/恢复命令，参见 `EmergencyStop`。
    uint8_t track_ctrl = 0;       ///< 轨迹控制子命令，参见 `TrackCtrl`。
    uint8_t grag_teach_ctrl = 0;  ///< 拖动示教子命令，参见 `DragTeachCtrl`；字段名保留了 Piper 原始代码中 "grag" 的拼写。
    uint8_t trajectory_index = 0; ///< 传输/回放子命令使用的轨迹索引。
    uint16_t name_index = 0;      ///< 轨迹名称索引（线上高字节在前）。
    uint16_t crc16 = 0;           ///< 可选整帧 CRC，取决于固件（高字节在前）。

    /// 将急停、轨迹和拖动示教字段格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgMotionCtrl_1(\n"
            << "  emergency_stop: " << int(emergency_stop) << ",\n"
            << "  track_ctrl: " << int(track_ctrl) << ",\n"
            << "  grag_teach_ctrl: " << int(grag_teach_ctrl) << ",\n"
            << "  trajectory_index: " << int(trajectory_index) << ",\n"
            << "  name_index: " << name_index << ",\n"
            << "  crc16: " << crc16 << "\n"
            << ")";
        return oss.str();
    }
};

/// 运动控制 2 载荷（CAN ID 0x151），组合机械臂运动模式配置：控制来源、运动类型、速度上限、
/// MIT 开关、保持时间和安装方向。大多数用户通过细粒度设置函数或 `sendMotionCtrl2()` 使用。
struct ArmMsgMotionCtrl_2
{
    uint8_t ctrl_mode = 0x01;        ///< 顶层控制来源，参见 `CtrlMode`，默认为 `CanCmd`。
    uint8_t move_mode = 0x01;        ///< 插补类型，参见 `MoveMode`，默认为 `MoveJ`。
    uint8_t move_spd_rate_ctrl = 50; ///< 速度上限百分比，范围 [0, 100]，默认 50。
    uint8_t mit_mode = 0x00;         ///< MIT 模式开关，参见 `MitMode`，默认为 `PositionVelocity`。
    uint8_t residence_time = 0;      ///< 离线轨迹路径点保持时间（秒）；0-254，255 表示终止。
    uint8_t installation_pos = 0x00; ///< 实际安装方向，参见 `InstallationPos`；0 表示保持不变。

    /// 将运动模式配置格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgMotionCtrl_2(\n"
            << "  ctrl_mode: " << int(ctrl_mode) << ",\n"
            << "  move_mode: " << int(move_mode) << ",\n"
            << "  move_spd_rate_ctrl: " << int(move_spd_rate_ctrl) << ",\n"
            << "  mit_mode: " << int(mit_mode) << ",\n"
            << "  residence_time: " << int(residence_time) << ",\n"
            << "  installation_pos: " << int(installation_pos) << "\n"
            << ")";
        return oss.str();
    }
};

/// 电机使能/失能命令载荷（CAN ID 0x471）。可通过 `enableRobot()` / `disableRobot()`（广播）
/// 或 `enableMotor()` / `disableMotor()`（单电机）使用。
struct ArmMsgMotorEnableDisableConfig
{
    uint8_t motor_num = 0xFF;   ///< 电机索引 1-6（单关节）、7（所有关节）或 0xFF（广播）。
    uint8_t enable_flag = 0x01; ///< 0x01 表示失能，0x02 表示使能。

    /// 将电机使能/失能命令格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgMotorEnableDisableConfig(\n"
            << "  motor_num: " << int(motor_num) << ",\n"
            << "  enable_flag: " << int(enable_flag) << "\n"
            << ")";
        return oss.str();
    }
};

/// 参数查询/配置载荷（CAN ID 0x477）。该消息为多用途消息，各字段分别触发不同的固件行为，
/// 参见对应枚举。
struct ArmMsgParamEnquiryAndConfig
{
    uint8_t param_enquiry = 0x00;                    ///< 查询子命令，参见 `ParamEnquiry`。
    uint8_t param_setting = 0x00;                    ///< 设置子命令，参见 `ParamSetting`。
    uint8_t data_feedback_0x48x = 0x00;              ///< 周期反馈开关，参见 `PeriodicFeedback48x`。
    uint8_t end_load_param_setting_effective = 0x00; ///< 为 0xAE 时应用下方的 `set_end_load`。
    uint8_t set_end_load = 0x03;                     ///< 末端负载设置，参见 `EndLoad`；默认 Invalid（不修改）。

    /// 将参数查询/配置字段格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgParamEnquiryAndConfig(\n"
            << "  param_enquiry: " << int(param_enquiry) << ",\n"
            << "  param_setting: " << int(param_setting) << ",\n"
            << "  data_feedback_0x48x: " << int(data_feedback_0x48x) << ",\n"
            << "  end_load_param_setting_effective: " << int(end_load_param_setting_effective) << ",\n"
            << "  set_end_load: " << int(set_end_load) << "\n"
            << ")";
        return oss.str();
    }
};

/// “搜索电机限制”查询载荷。`piperInit()` 会为每个关节发送一次，以填充各电机的角度/速度/
/// 加速度限制缓存。CAN ID 0x472。
struct ArmMsgSearchMotorMaxAngleSpdAccLimit
{
    uint8_t motor_num = 1;         ///< 电机索引 1-6。
    uint8_t search_content = 0x01; ///< 0x01 表示查询角度/最大速度；0x02 表示查询最大加速度。

    /// 将电机限制查询格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgSearchMotorMaxAngleSpdAccLimit(\n"
            << "  motor_num: " << int(motor_num) << ",\n"
            << "  search_content: " << int(search_content) << "\n"
            << ")";
        return oss.str();
    }
};

/// 机械臂返回的指令响应确认（CAN ID 0x476）。在执行置零、清除错误等一次性命令后返回，
/// 包含所响应指令的索引以及成功标志。
struct ArmMsgInstructionResponseConfig
{
    uint8_t instruction_index = 0;        ///< 所响应指令的低字节（例如对 0x471 的响应为 0x71）。
    uint8_t zero_config_success_flag = 0; ///< 置零/配置操作成功时为 0x01，否则为 0x00。

    /// 将指令响应/确认信息格式化为字符串，便于日志和调试。
    std::string toString() const
    {
        std::ostringstream oss;
        oss << "ArmMsgInstructionResponseConfig(\n"
            << "  instruction_index: " << int(instruction_index) << ",\n"
            << "  zero_config_success_flag: " << int(zero_config_success_flag) << "\n"
            << ")";
        return oss.str();
    }
};
