# 通 用 GPIO 端口

## 1. 职责

提供运行期的引脚配置与电平读写：

- 把引脚配置成输入（带上下拉）或输出（推挽/开漏）。
- 读电平、写电平。

不负责：引脚复用（SPI/UART 的 AF 配置由各自外设初始化完成）、板级引脚分配、去抖、外部中断（属于 `exti` 端口）。

## 2. 契约

| 接口 | 返回 | 上下文 | 说明 |
|---|---|---|---|
| `configure_input(pin, pull)` | `bool` | 启动、任务 | 端口或编号非法返回 `false` |
| `configure_output(pin, type, speed)` | `bool` | 启动、任务 | 配置后输出低电平 |
| `write(pin, high)` | `void` | 任意 | 非法引脚断言；写入失败直接返回 |
| `read(pin, high)` | `bool` | 任意，含中断 | 非法引脚返回 `false`，不修改 `high` |

`read` 用返回值表示“是否读到”，避免用 `true/false` 同时表达“高电平”和“失败”。

## 3. 引脚表示

```cpp
using Pin = std::uint16_t;   // 编码由后端定义
```

上层只透传 ID，不解释位含义。STM32 后端把 ID 编码为 `(端口序号 << 4) | 引脚号`，解码时校验范围，并提供与原理图同名的常量：

```cpp
#include "STM32/stm32_pin.hpp"

gpio.write(unimx::csp::stm32::PC15, true);   // 使能 5V
```

- 不出现 `GPIO_TypeDef *` 和 HAL 宏，Ports 层可以在主机上用假实现替换。
- STM32 的端口映射用 `switch`，没有用地址加法，避免不同系列端口不连续。
- 端口不存在（例如小封装没有 GPIOK）时 `configure_*` 返回 `false`，`write` 触发断言。
- ESP32 这类没有端口概念的芯片，直接把 GPIO 编号当 ID，不需要改 `Gpio` 接口。

## 4. 配置语义

- `configure_output` 先把输出锁存器写 0，再配置模式，保证重配后不会残留上一个状态的高电平。
- 输出速度只影响边沿斜率，不改变逻辑电平；默认 `low` 足够驱动 LED、片选和方向脚。
- 开漏输出必须由外部上拉，端口不会自动打开内部上拉。
- 输入模式支持内部上拉/下拉，配置为 `none` 时引脚浮空。

## 5. 上下文

- `configure_input` / `configure_output` 会调用 HAL 初始化，只应在启动阶段或任务上下文执行；不要在中断里重配引脚。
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
    explicit StatusLed(unimx::csp::Gpio &gpio, unimx::csp::Pin pin) : gpio_{gpio}, pin_{pin}
    {
        gpio_.configure_output(pin_, unimx::csp::PinOutputType::PushPull,
                               unimx::csp::PinSpeed::Low);
    }

    void set_high(bool high) { gpio_.write(pin_, high); }

private:
    unimx::csp::Gpio &gpio_;
    unimx::csp::Pin pin_;
};
```

读输入：

```cpp
bool high = false;
if (gpio.read(unimx::csp::stm32::PC13, high))
{
    // high 有效
}
```

## 8. 验证清单

- [ ] 输出配置后默认低电平，重配不会残留高电平。
- [ ] 输入上拉/下拉在悬空时读到预期电平。
- [ ] 开漏输出接外部上拉时高低电平正确。
- [ ] 非法引脚编码（端口超过 K、高位越界）返回 `false`，不访问野地址。
- [ ] 中断里调用 `read` 不影响任务侧定时。
