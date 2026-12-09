#include "Config/teleop_config.h"
#include "Control/dual_arm_teleop.h"

#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>

namespace {

std::atomic<int> g_stop_count{0};

void onSignal(int) { g_stop_count.fetch_add(1); }

} // namespace

int main(int argc, char* argv[]) {
    teleop::TeleopConfig cfg;
    bool show_help = false;
    if (!teleop::parseArgs(argc, argv, cfg, show_help)) {
        teleop::printUsage(argv[0]);
        return 1;
    }
    if (show_help) {
        teleop::printUsage(argv[0]);
        return 0;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    teleop::DualArmTeleop teleop(cfg);
    if (!teleop.init(g_stop_count)) return 1;

    if (!teleop.homeOnStart(g_stop_count)) {
        teleop.shutdown();
        std::cout << "Startup aborted safely (joints kept enabled).\n";
        return 0;
    }

    std::cout << "Running (" << cfg.loop_hz << " Hz, backend="
              << (cfg.backend == teleop::EeBackend::MoveP ? "movep" : "dls")
              << (cfg.pos_only ? ", pos-only" : "")
              << (cfg.dry_run ? ", dry-run" : "")
              << "). Waiting for master UDP stream to settle & auto-latch; press Ctrl+C to return home & exit.\n";

    const auto period = std::chrono::microseconds(1000000 / cfg.loop_hz);
    const auto print_period = std::chrono::milliseconds(cfg.print_ms);
    auto next_tick = std::chrono::steady_clock::now();
    auto last_print = next_tick;
    uint64_t tick = 0;

    while (g_stop_count.load() == 0) {
        teleop.update(++tick);

        const auto now = std::chrono::steady_clock::now();
        if (now - last_print >= print_period) {
            last_print = now;
            teleop.printStatus();
        }

        next_tick += period;
        if (next_tick < now) next_tick = now;
        std::this_thread::sleep_until(next_tick);
    }

    const bool disabled_after_park = teleop.homeOnExit(g_stop_count);
    teleop.shutdown();
    if (disabled_after_park) {
        std::cout << "Exited safely (parked & motors disabled).\n";
    } else {
        std::cout << "Exited safely (joints kept enabled).\n";
    }
    return 0;
}
