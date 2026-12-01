# 通 用 GPIO 端口

## 1. 职责

提供运行期的引脚配置与电平读写：

- 把引脚配置成输入（带上下拉）或输出（推挽/开漏）。
- 读电平、写电平。

不负责：引脚复用（SPI/UART 的 AF 配置由各自外设初始化完成）、板级引脚分配、去抖、外部中断（属于 `exti` 端口）。

## 2. 契约

| 接口 | 返回 | 上下文 | 说明 |
|---|---|---|---|
| `set_input(pin, pull)` | `bool` | 启动、任务 | 端口或编号非法返回 `false` |
| `set_output(pin, type, initial_high, speed)` | `bool` | 启动、任务 | 配置后输出 `initial_high` 指定的电平 |
| `write(pin, high)` | `void` | 任意 | 非法引脚断言；写入失败直接返回 |
| `read(pin)` | `std::optional<bool>` | 任意，含中断 | 引脚非法返回 `nullopt`，否则返回电平 |

`read` 用三态表达：“引脚不存在”和“读到低电平”不再混淆。`nullopt` 表示引脚或端口非法，`true` / `false` 是真实电平。

## 3. 引脚表示

```cpp
using Pin = std::uint16_t;   // 编码由后端定义
```

上层只透传 ID，不解释位含义。STM32 后端把 ID 编码为 `(端口序号 << 4) | 引脚号`，解码时校验范围，并提供与原理图同名的常量：

```cpp
#include "STM32/stm32_pin.hpp"

gpio.write(unimux::csp::stm32::PC15, true);   // 使能 5V
```

- 不出现 `GPIO_TypeDef *` 和 HAL 宏，Ports 层可以在主机上用假实现替换。
- STM32 的端口映射用 `switch`，没有用地址加法，避免不同系列端口不连续。
- 端口不存在（例如小封装没有 GPIOK）时 `configure_*` 返回 `false`，`write` 触发断言。
- ESP32 这类没有端口概念的芯片，直接把 GPIO 编号当 ID，不需要改 `Gpio` 接口。

## 4. 配置语义

- `set_output` 先把输出锁存器写成 `initial_high` 指定的电平，再配置输出模式，保证切换瞬间即为目标电平、不产生毛刺。
- 片选、使能这类“配置后必须为高”的引脚，应传 `initial_high = true`，而不是配置完再 `write`。
- 输出速度只影响边沿斜率，不改变逻辑电平；默认 `low` 足够驱动 LED、片选和方向脚。
- 开漏输出必须由外部上拉，端口不会自动打开内部上拉。
- 输入模式支持内部上拉/下拉，配置为 `none` 时引脚浮空。

## 5. 上下文

- `set_input` / `set_output` 会调用 HAL 初始化，只应在启动阶段或任务上下文执行；不要在中断里重配引脚。
- `write` / `read` 是寄存器读写，可在中断中直接调用。
- 同一引脚被多个任务读写时，调用方负责互斥；端口本身不加锁。

## 6. 与旧 csp 的关系

旧代码的引脚初始化由 CubeMX 生成的 `MX_GPIO_Init()` 完成，业务直接调用 `HAL_GPIO_WritePin`。新端口不接管 CubeMX 的初始化，只提供：

- 运行期把某个引脚改成输入/输出；
- 统一的可测试抽象，方便 Device 层注入假实现。

两者操作同一组寄存器，新旧代码不要对同一引脚做相反的配置。

## 7. 用法

```cpp
#include "Ports/gpio.hpp"

class StatusLed
{
public:
    explicit StatusLed(unimux::csp::Gpio &gpio, unimux::csp::Pin pin) : gpio_{gpio}, pin_{pin}
    {
        gpio_.set_output(pin_, unimux::csp::PinOutputType::PushPull, false,
                         unimux::csp::PinSpeed::Low);
    }

    void set_high(bool high) { gpio_.write(pin_, high); }

private:
    unimux::csp::Gpio &gpio_;
    unimux::csp::Pin pin_;
};
```

读输入：

```cpp
const std::optional<bool> level = gpio.read(unimux::csp::stm32::PC13);
if (!level.has_value())
{
    // 引脚非法
}
else if (*level)
{
    // 高电平
}
```

## 8. 验证清单

- [ ] 输出配置后为 `initial_high` 指定的电平，且切换瞬间无毛刺。
- [ ] 输入上拉/下拉在悬空时读到预期电平。
- [ ] 开漏输出接外部上拉时高低电平正确。
- [ ] 非法引脚编码（端口超过 K、高位越界）返回 `false`，不访问野地址。
- [ ] 中断里调用 `read` 不影响任务侧定时。
