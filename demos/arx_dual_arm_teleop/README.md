# arx_dual_arm_teleop

ARX5 / X5lite（A 机）通过 UDP 以 200 Hz 末端位姿（End-Effector）映射遥操同向摆放的双臂松灵 PiPER（B 机）。

## 目录结构

```
arx_dual_arm_teleop/
├── CMakeLists.txt
├── start_b_teleop.sh                 # B 机启动脚本（默认右臂 can0 / 左臂 can1）
├── include/
│   ├── Config/
│   │   └── teleop_config.h           # 配置参数、启动/退出回归位姿与命令行解析声明
│   ├── Comm/
│   │   └── udp_receiver.h            # 64B AXRP 位姿包协议与非阻塞 UDP 接收
│   ├── Kinematics/
│   │   └── piper_ik.h                # FK / 几何雅可比 / DLS 数值逆解声明
│   └── Control/
│       ├── arm_channel.h             # 单臂末端遥操通道（静止检测锁存/斜坡/DLS/MoveP）
│       └── dual_arm_teleop.h         # 双臂协调器（同步启动回归 / 退出回归）
├── src/
│   ├── Config/teleop_config.cpp
│   ├── Comm/udp_receiver.cpp
│   ├── Kinematics/piper_ik.cpp
│   ├── Control/
│   │   ├── arm_channel.cpp
│   │   └── dual_arm_teleop.cpp
│   └── main.cpp
├── test/
│   └── piper_ik_test.cpp             # 离线 FK/雅可比/DLS-IK 单元测试
└── scripts/
    ├── arx_pose_udp_sender.py        # A 机单进程双臂事件驱动位姿 UDP 转发脚本
    └── start_arx_udp_teleop.sh       # A 机一键同时拉起 A+B 双机脚本
```

## 编译与离线测试

```bash
cmake -S demos/arx_dual_arm_teleop -B demos/arx_dual_arm_teleop/build -DCMAKE_BUILD_TYPE=Release
cmake --build demos/arx_dual_arm_teleop/build -j
ctest --test-dir demos/arx_dual_arm_teleop/build --output-on-failure
```

## A 机一条命令启动 A + B 两套臂

```bash
# 在 A 机（jgl20:~/4myarms_backup_20261203）执行一条命令即可同时启动 A+B：
./Demo/arx_dual_arm_teleop/start_arx_udp_teleop.sh

# 常用透传选项：
./Demo/arx_dual_arm_teleop/start_arx_udp_teleop.sh --speed 30          # 首次低速测试
./Demo/arx_dual_arm_teleop/start_arx_udp_teleop.sh --dry-run           # 仅收包核验，不下发 PiPER 运动
./Demo/arx_dual_arm_teleop/start_arx_udp_teleop.sh --backend movep     # 切换固件 MoveP 后端对照
./Demo/arx_dual_arm_teleop/start_arx_udp_teleop.sh --local-only        # 仅启动 A 机（不通过 SSH 拉起 B 机）
```

- **启动行为**：主臂自动回归起始位；从臂自动平滑回归至微抬紧凑工作起点 `[0°, 45°, -25°, 0°, 20°, 0°]`（避开 `q=0` 奇异点），等主臂回归静止约 `0.3 s` 后自动锁存零点进入 200 Hz 跟随。
- **退出行为**：按一次 `Ctrl+C` 立刻断开 UDP 联动，并同时触发主臂（`'r'`）与从臂（回 `[0°, 0°, 0°, 0°, 0°, 0°]` + 闭合夹爪）平滑回归；回归途中再按一次 `Ctrl+C` 可立即中断并安全退出（不失能不掉电）。
