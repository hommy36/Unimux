// 由链接器保留此函数以检查应用侧的头文件与链接，不在固件启动时运行。
#include "Platform/platform.hpp"
#include "Communication/snapshot.hpp"
#include "Motor/dji_motor.hpp"
#include "Platform/STM32/stm32_interrupt.hpp"
#include "OS/os.hpp"
#include "Planner/online.hpp"

extern "C" void unimux_board_link_check(FDCAN_HandleTypeDef &fdcan, UART_HandleTypeDef &uart)
{
    namespace thm = unimux;
    namespace platform = thm::bsp::platform;
    platform::Clock clock;
    platform::CAN bus{fdcan};
    platform::UART stream{uart, platform::UARTMode::DMA};
    thm::device::DJIMotor device{{}};
    thm::device::DJIMotorBus group{bus};
    thm::system::Snapshot<thm::device::MotorFeedback, thm::bsp::stm32::InterruptMask> feedback;
    thm::system::Signal signal;
    thm::system::Mutex mutex;
    static std::uint32_t stack[256];
    thm::system::Task task{"probe", nullptr, nullptr, stack, sizeof(stack), 1U};
    thm::algorithm::OnlinePlanner planner{{{1.0f, 1.0f}}};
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
    (void)thm::system::now_ms();
}
