# USB CDC

USB CDC 有两套后端，接口相同、按 HAL 后端选择：

| 后端 | 位置 | 依赖 |
|---|---|---|
| ST USB Device | `Csp/STM32/Hal1/stm32_usb_cdc.*` | CubeMX + HAL1 |
| Azure USBX | `Csp/STM32/Hal2/stm32_usb_cdc.*` | CubeMX2 + USBX Device Standalone |

CubeMX 负责初始化 USB 设备。两个 H723 固件通过 CDC 接收回调里的 `ThmlibUsbCdc_Receive()` 把数据交给已注册的 `Stm32UsbCdc`。应用在板级装配中创建驱动，并保持 CubeMX USB 句柄在整个外设运行期内有效。

`write(core::ByteView, core::Duration)` 接受 1～512 字节。驱动先把数据拷贝到固定的发送暂存区，在 USB 栈释放该区前阻止其他发送覆盖它。调用结束后，调用方可立即复用自己的缓冲区。

| 返回状态 | 含义 |
|---|---|
| `Ok` | USB 栈报告发送完成 |
| `Busy` | 上次传输仍在进行，本次没有提交 |
| `Timeout` | 本次已经提交，等待完成超时。USB 栈继续持有驱动的暂存区 |
| `NotReady` | USB 未配置、驱动未注册，或当前上下文不能等待 |
| `InvalidArgument` | 缓冲为空、超过上限或超时为负 |
| `PlatformError` | USB 栈拒绝提交 |

任务上下文可以发送。绑定驱动的 USB 句柄应统一通过该驱动写入。接收缓冲满时覆盖最旧字节，`read()` 读取并消费，`peek()` 拷贝但保留数据。
