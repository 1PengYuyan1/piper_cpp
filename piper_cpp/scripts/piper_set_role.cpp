#include "piper_cpp/interface/piper_interface_v2.h"
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

// 一次性设置主从角色的工具。对应 `piper_set_master.py` / `piper_set_slave.py`。
//
// 重要：从主臂切回从臂时，必须重新上电，运动命令才会重新生效。
// 该设置会跨重启持久保存，直到再次修改。
//
// 参数（必须指定一个）：
//   --master    将本机械臂设置为主臂/示教臂（重力补偿自由拖动，忽略控制命令）。
//   --slave     将本机械臂设置为从臂/运动输出臂（正常 SDK 控制模式）。

/// 入口函数：保存请求的主臂/从臂角色配置。
int main(int argc, char* argv[])
{
    enum class Role
    {
        Unset,
        Master,
        Slave
    } role = Role::Unset;

    for (int i = 1; i < argc; ++i)
    {
        std::string a = argv[i];
        if (a == "--master")
            role = Role::Master;
        else if (a == "--slave")
            role = Role::Slave;
        else
        {
            std::cerr << "usage: piper_set_role (--master | --slave)\n";
            return 1;
        }
    }
    if (role == Role::Unset)
    {
        std::cerr << "Specify --master or --slave.\n";
        return 1;
    }

    using namespace piper_cpp;
    PiperInterfaceV2 piper("can0");
    if (!piper.connectPort(/*can_init=*/true, /*piper_init=*/false, /*start_threads=*/false))
    {
        std::cerr << "Failed to open CAN port\n";
        return 1;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    if (role == Role::Master)
    {
        std::cout << "Configuring this arm as the leader/teaching arm (0xFA).\n";
        piper.setAsMasterArm();
        std::cout << "Done. Arm now in free-drive; motion commands will be ignored until\n"
                     "switched back to slave AND power-cycled.\n";
    }
    else
    {
        std::cout << "Configuring this arm as the follower/motion-output arm (0xFC).\n";
        piper.setAsSlaveArm();
        std::cout << "Done. If the arm was previously in master mode, POWER-CYCLE it now\n"
                     "before motion commands will take effect.\n";
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    piper.disconnectPort(std::chrono::milliseconds{200});
    return 0;
}
