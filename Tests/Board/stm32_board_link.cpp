// 由链接器保留此函数以检查应用侧的头文件与链接，不在固件启动时运行。
#include "unimux/pal/platform/platform.hpp"
#include "unimux/system/communication/snapshot.hpp"
#include "unimux/device/actuator/motor/dji_motor.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include "unimux/system/os/os.hpp"
#include "unimux/algorithm/planner/online.hpp"
#include <cstdint>

extern "C" void unimux_board_link_check(FDCAN_HandleTypeDef &fdcan, UART_HandleTypeDef &uart)
{
    namespace platform = unimux::pal::platform;
    namespace stm32 = unimux::pal::stm32;

    platform::Clock clock;
    platform::CAN bus{fdcan};
    platform::UART stream{uart, platform::UARTMode::DMA};

    unimux::device::DJIMotor device{unimux::device::DJIMotorConfig{}};
    unimux::device::DJIMotorBus group{bus};
    unimux::system::Snapshot<unimux::device::MotorFeedback, stm32::InterruptMask> feedback;
    unimux::system::Signal signal;
    unimux::system::Mutex mutex;
    static std::uint32_t stack[256];
    unimux::system::StaticTask task{"probe", unimux::system::TaskFunction{}, stack, sizeof(stack), 1U};
    unimux::algorithm::OnlinePlanner planner{unimux::algorithm::OnlinePlannerParams{}};

    (void)signal;
    (void)mutex;
    (void)task;
    (void)clock.init();
    (void)bus.start();
    (void)stream.start_rx();
    (void)group.add(device);
    (void)group.send();
    feedback.write(device.feedback());
    (void)planner.set_target(1.0f);
    (void)unimux::system::now();
}
