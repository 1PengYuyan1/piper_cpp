#include "Config/teleop_config.h"

#include <cstdlib>
#include <iostream>
#include <sstream>

namespace teleop {

namespace {

bool parseVec3(const std::string& s, std::array<double, 3>& out) {
    std::stringstream ss(s);
    std::string tok;
    for (int i = 0; i < 3; ++i) {
        if (!std::getline(ss, tok, ',')) return false;
        out[i] = std::stod(tok);
    }
    return true;
}

} // namespace

void printUsage(const char* prog) {
    std::cout << "Usage: " << prog << " [options]\n"
              << "  --arms <both|right|left>     Active arms (default: both)\n"
              << "  --backend <dls|movep>        IK backend (default: dls)\n"
              << "  --can-right / --can-left     CAN ports (default: can0 / can1)\n"
              << "  --port-right / --port-left   UDP ports (default: 15001 / 15002)\n"
              << "  --speed <0..100>             Firmware speed % (default: 100)\n"
              << "  --smooth <0.05..1.0>         Low-pass alpha (default: 0.90)\n"
              << "  --max-vel-deg <deg/s>        Max joint velocity (default: 360)\n"
              << "  --ramp-sec <sec>             Soft-start ramp duration (default: 0.50)\n"
              << "  --home-speed <0..100>        Homing MoveJ speed % (default: 25)\n"
              << "  --no-home                    Skip both startup and exit homing\n"
              << "  --no-start-home              Skip startup ready-pose homing\n"
              << "  --no-exit-home               Skip exit park-pose homing\n"
              << "  --pos-scale <scale>          Translation scale factor (default: 1.0)\n"
              << "  --pos-only                   Keep initial orientation fixed (translation only)\n"
              << "  --align-rpy-right <r,p,y>    Right base alignment RPY in deg\n"
              << "  --align-rpy-left <r,p,y>     Left base alignment RPY in deg\n"
              << "  --ws-min <x,y,z>             Workspace min box in m\n"
              << "  --ws-max <x,y,z>             Workspace max box in m\n"
              << "  --no-gripper                 Disable gripper control\n"
              << "  --dry-run                    Read-only mode (no CAN motion output)\n";
}

bool parseArgs(int argc, char* argv[], TeleopConfig& cfg, bool& show_help) {
    show_help = false;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&](const char* flag) -> const char* {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for " << flag << "\n";
                return nullptr;
            }
            return argv[++i];
        };

        if (a == "-h" || a == "--help") {
            show_help = true;
            return true;
        } else if (a == "--arms") {
            const char* v = next("--arms");
            if (!v) return false;
            std::string s(v);
            if (s == "right") cfg.mode = ArmMode::Right;
            else if (s == "left") cfg.mode = ArmMode::Left;
            else cfg.mode = ArmMode::Both;
        } else if (a == "--backend") {
            const char* v = next("--backend");
            if (!v) return false;
            cfg.backend = (std::string(v) == "movep") ? EeBackend::MoveP : EeBackend::Dls;
        } else if (a == "--can-right") {
            const char* v = next("--can-right");
            if (!v) return false;
            cfg.right.can_port = v;
        } else if (a == "--can-left") {
            const char* v = next("--can-left");
            if (!v) return false;
            cfg.left.can_port = v;
        } else if (a == "--port-right") {
            const char* v = next("--port-right");
            if (!v) return false;
            cfg.right.udp_port = std::atoi(v);
        } else if (a == "--port-left") {
            const char* v = next("--port-left");
            if (!v) return false;
            cfg.left.udp_port = std::atoi(v);
        } else if (a == "--speed") {
            const char* v = next("--speed");
            if (!v) return false;
            cfg.speed_pct = std::atoi(v);
        } else if (a == "--smooth") {
            const char* v = next("--smooth");
            if (!v) return false;
            cfg.smooth_alpha = std::atof(v);
        } else if (a == "--max-vel-deg") {
            const char* v = next("--max-vel-deg");
            if (!v) return false;
            cfg.max_vel_deg_s = std::atof(v);
        } else if (a == "--ramp-sec") {
            const char* v = next("--ramp-sec");
            if (!v) return false;
            cfg.ramp_sec = std::atof(v);
        } else if (a == "--home-speed") {
            const char* v = next("--home-speed");
            if (!v) return false;
            cfg.home_speed_pct = std::atoi(v);
        } else if (a == "--no-home") {
            cfg.home_on_start = false;
            cfg.home_on_exit = false;
        } else if (a == "--no-start-home") {
            cfg.home_on_start = false;
        } else if (a == "--no-exit-home") {
            cfg.home_on_exit = false;
        } else if (a == "--pos-scale") {
            const char* v = next("--pos-scale");
            if (!v) return false;
            cfg.pos_scale = std::atof(v);
        } else if (a == "--pos-only") {
            cfg.pos_only = true;
        } else if (a == "--align-rpy-right") {
            const char* v = next("--align-rpy-right");
            if (!v || !parseVec3(v, cfg.right.base_align_rpy_deg)) return false;
        } else if (a == "--align-rpy-left") {
            const char* v = next("--align-rpy-left");
            if (!v || !parseVec3(v, cfg.left.base_align_rpy_deg)) return false;
        } else if (a == "--ws-min") {
            const char* v = next("--ws-min");
            if (!v || !parseVec3(v, cfg.ws_min_m)) return false;
        } else if (a == "--ws-max") {
            const char* v = next("--ws-max");
            if (!v || !parseVec3(v, cfg.ws_max_m)) return false;
        } else if (a == "--with-gripper") {
            cfg.with_gripper = true;
        } else if (a == "--no-gripper") {
            cfg.with_gripper = false;
        } else if (a == "--dry-run") {
            cfg.dry_run = true;
        } else {
            std::cerr << "Unknown option: " << a << "\n";
            return false;
        }
    }
    return true;
}

} // namespace teleop
