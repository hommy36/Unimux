# USB CDC

USB CDC 有两套后端，接口相同、按 HAL 后端选择，并且都实现 `UARTPort`——对 Device 层来说它就是一条字节流串口，和物理串口可以互换。

| 后端 | 位置 | 依赖 |
|---|---|---|
| ST USB Device | `Pal/Platform/STM32/Hal1/stm32_usb_cdc.*` | CubeMX + HAL1 |

> USB CDC 后端依赖工程的 USB 设备栈头文件（Hal1 是 `usbd_cdc.h`，Hal2 是 USBX），
> 两代都用构建开关 `UNIMUX_STM32_USBX_CDC=ON` 接进来：不开就不编、不在平台伞头里暴露
> `platform::USBCDC` 别名。这样没启用 USB 的工程不会因为缺 USB 头文件而编不过。
| Azure USBX | `Pal/Platform/STM32/Hal2/stm32_usb_cdc.*` | CubeMX2 + USBX Device Standalone |

```cpp
pal::UARTPort &link = cdc;      // VOFA / 日志 / 上位机协议
link.write(frame, size);
```

## 发送

`write` 非阻塞：数据拷进 3 槽环形队列（每槽 256 字节）就返回，`Ok` 表示受理，`Busy` 表示队列满，`NotReady` 表示主机没打开串口，`OutOfRange` 表示超过单帧上限。`write_blocking` 提交后等主机取走，`timeout` 为 0 表示只提交不等待。

CDC 和 UART 有三处物理差异，本实现按下面的方式处理：

| 差异 | 处理 |
|---|---|
| IN 传输要主机发令牌才会完成 | 用 DTR 判断可达性，DTR 撤销时清队列并返回 `NotReady`，不往队列里堆陈旧数据 |
| 整包结尾需要零长包 | `size % 64 == 0` 时自动补一个零长包，否则主机的 `read()` 收不到帧尾 |
| 同一时刻只允许一个 IN 传输 | 队列持有缓冲到发送完成，队头出队后再启动下一帧 |

## 返回状态

| 状态 | 含义 |
|---|---|
| `Ok` | 已受理，由 USB 栈异步发送 |
| `Busy` | 队列已满，本次未入队 |
| `Timeout` | `write_blocking` 等主机取走超时 |
| `NotReady` | 未枚举、主机关了串口（DTR=0），或上下文不允许阻塞 |
| `InvalidArgument` | 指针为空或长度为 0 |
| `OutOfRange` | 单帧超过 256 字节 |
| `PlatformError` | USB 栈拒绝提交，`detail` 为失败阶段 |

## 接线

### ST USB Device（HAL1）

CubeMX 负责初始化 USB 设备，应用在板级装配中创建驱动并保持 USB 句柄在整个外设运行期内有效。`usbd_cdc_if.c` 的 USER CODE 段需要挂三个钩子：

```c
/* CDC_Receive_FS */
ThmlibUSBCDC_Receive(&hUsbDeviceFS, Buf, *Len);

/* CDC_TransmitCplt_FS */
ThmlibUSBCDC_TransmitCplt(&hUsbDeviceFS);

/* CDC_Control_FS, SET_CONTROL_LINE_STATE */
ThmlibUSBCDC_ControlLineState(&hUsbDeviceFS,
    (wLength >= 2U && (Buf[0] & 0x01U) != 0U) ? 1U : 0U);
```

第二个钩子驱动发送队列出队，第三个钩子把主机的 DTR 交给驱动；缺任何一个都会表现为“只能发一帧”或“发不出去”。

### USBX（HAL2）

由同一 USB 服务上下文持有一个长生命周期的 `STM32USBCDC`。在生成的 CDC ACM activate / deactivate 回调中，把收到的 `UX_SLAVE_CLASS_CDC_ACM` 实例分别传给 `activate()` 和 `deactivate()`：

```cpp
platform::USBCDC cdc;

void app_cdc_activate(UX_SLAVE_CLASS_CDC_ACM &instance)
{
    cdc.activate(instance);
}

void app_cdc_deactivate(const UX_SLAVE_CLASS_CDC_ACM &instance)
{
    cdc.deactivate(instance);
}

// 每轮 USBX 设备处理后
cdc.poll();
```

`poll()` 负责读取 DTR、推进在途发送、补零长包并取走新数据。`activate` / `deactivate` / `poll` 和所有收发调用必须在同一个 USB 服务上下文里执行。

## 接收

`read()` 读取并消费，`peek()` 拷贝但保留数据，`read_available()` 返回积压字节数。接收缓冲 512 字节，满时覆盖最旧字节。
