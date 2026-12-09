/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-07
================================================================================
 * @brief unimux 库文件:examples/main.cpp
================================================================================
 */
// 最小装配示例:两个周期任务、一个采样通道、两个健康源、看门狗与安全状态回调。
// 应用代码只使用 unimux 的公共接口,不出现任何 RTOS 调用。
#include "unimux/pal/ports/watchdog.hpp"
#include "unimux/system/runtime.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <thread>

namespace
{
using namespace unimux::system;
using unimux::core::ms;

// 示例用的看门狗。板上换成 pal 的实现即可,接口不变。
class ExampleWatchdog final : public unimux::pal::WatchdogPort
{
public:
    [[nodiscard]] unimux::core::Status init(unimux::core::Duration timeout) noexcept override
    {
        timeout_ = timeout;
        running_ = true;
        return unimux::core::Ok;
    }

    [[nodiscard]] unimux::core::Status kick() noexcept override
    {
        kicks.fetch_add(1U);
        return unimux::core::Ok;
    }

    [[nodiscard]] bool is_running() const noexcept override
    {
        return running_;
    }

    std::atomic<std::uint32_t> kicks{0U};

private:
    unimux::core::Duration timeout_{};
    bool running_{false};
};

ExampleWatchdog g_watchdog;

// 遥控链路状态:由通信任务更新,健康源只读。
std::atomic<bool> g_link_ok{true};

// 监督任务 10 ms 一拍;安全任务优先级高于监督任务与全部业务任务。
// 主机上线程调度粒度在十毫秒量级,周期与期限都取得比它宽,演示里才不会误判超期。
RuntimeConfig runtime_config()
{
    return RuntimeConfig{ms{10}, 4U, 5U, 1024U, 1024U, ms{50}};
}
}    // namespace

int main()
{
    static Runtime<8192U> runtime{runtime_config()};

    // 采样通道:每 10 ms 读一次姿态,100 ms 没有新样本判为离线。
    if (!runtime.add_sample_channel({"imu", ms{10}, ms{100}},
                                    [](unimux::core::TimePoint)
                                    {
                                        return true;
                                    }).is_ok())
    {
        return 1;
    }

    // 健康源一:姿态采样离线。
    if (!runtime.add_health_source({"imu_offline", ms{100}, false},
                                   [](unimux::core::TimePoint now)
                                   {
                                       const auto samples = runtime.samples();
                                       return !samples.is_ok() ||
                                              !samples.value().is_online(0U, now);
                                   }).is_ok())
    {
        return 1;
    }

    // 健康源二:遥控失联,锁存到人工清除。
    if (!runtime.add_health_source({"rc_link", ms{200}, true},
                                   [](unimux::core::TimePoint)
                                   {
                                       return !g_link_ok.load();
                                   }).is_ok())
    {
        return 1;
    }

    // 控制任务:20 ms 一拍,100 ms 内没有报到就判超期。
    if (!runtime.add_task({"control", ms{20}, ms{100}, 1024U, 3U, TimerSource::Periodic,
                           [](unimux::core::TimePoint)
                           {
                               // 控制计算
                           }}).is_ok())
    {
        return 1;
    }

    // 遥测任务:50 ms 一拍,期限 200 ms。
    if (!runtime.add_task({"telemetry", ms{50}, ms{200}, 1024U, 1U, TimerSource::Periodic,
                           [](unimux::core::TimePoint)
                           {
                               // 遥测上报
                           }}).is_ok())
    {
        return 1;
    }

    // 安全动作由内置的最高优先级安全任务执行,不在监督任务里直接做。
    if (!runtime.set_safe_state_handler([](std::uint32_t faults, std::uint32_t missed) noexcept
                                        {
                                            std::printf("safe state: faults=0x%08x missed=0x%08x\n",
                                                        static_cast<unsigned>(faults),
                                                        static_cast<unsigned>(missed));
                                        }).is_ok())
    {
        return 1;
    }

    if (!runtime.start(g_watchdog, ms{500}).is_ok())
    {
        return 1;
    }

    // 固件工程里 main 到这里就不再返回。主机示例跑 500 ms 后演示协作式停止:
    // 各任务在下一个节拍退出,进程随之结束。
    std::this_thread::sleep_for(std::chrono::milliseconds{500});
    runtime.request_stop();
    std::this_thread::sleep_for(std::chrono::milliseconds{100});

    std::uint32_t sample_count = 0U;
    const auto samples = runtime.samples();
    if (samples.is_ok())
    {
        const auto imu = samples.value().health(0U);
        if (imu.is_ok())
        {
            sample_count = imu.value().samples;
        }
    }
    std::uint32_t faults = 0U;
    const auto health = runtime.health();
    if (health.is_ok())
    {
        faults = health.value().faults();
    }
    std::printf("kicks=%u samples=%u faults=0x%08x\n",
                static_cast<unsigned>(g_watchdog.kicks.load()),
                static_cast<unsigned>(sample_count),
                static_cast<unsigned>(faults));
    return 0;
}
