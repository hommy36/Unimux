# rc.hpp

遥控器接收机解析。支持大疆 DBUS(DR16)和 SBUS/WBUS,通过 UART 环形缓冲自行重同步。

## 1. 接口

```cpp
enum class RcProtocol : std::uint8_t { Dbus, Sbus };

struct RcConfig
{
    RcProtocol protocol{RcProtocol::Dbus};
    core::Duration online_timeout{std::chrono::milliseconds{100}};
};

class Rc
{
public:
    Rc(pal::UartPort &uart, const RcConfig &config) noexcept;

    bool poll(core::TimePoint now) noexcept;
    RcState state() const noexcept;
    bool is_key_pressed(std::uint8_t index) const noexcept;
    bool is_online(core::TimePoint now) const noexcept;
    std::uint32_t checksum_errors() const noexcept;
};
```

`RcState` 主要内容:

| 字段 | 说明 |
|---|---|
| `channel[16]` | 归一化 -1~1;DBUS 只填前 4 个 |
| `wheel` | DBUS 滚轮,归一化 |
| `s1` / `s2` | 三档开关,原始值 1/2/3 |
| `mouse_x/y/z` | DBUS 鼠标增量 |
| `is_left_clicked` 等 | DBUS 鼠标按键 |
| `keyboard` | 16 位键盘位图;SBUS 的数字通道占 bit0/bit1 |
| `is_frame_lost` / `is_fail_safe` | 连续 5 帧才置位 |
| `is_valid` / `timestamp` | 是否收到过帧、时间戳 |

## 2. 帧格式

**DBUS**:18 字节,无帧头。

- 前 4 个通道、滚轮都是 11 位,范围 364~1684,中值 1024。
- 第 5 字节高 4 位是 S1/S2。
- 下标 6～11 是鼠标 X/Y/Z，12～13 是左、右键。
- 下标 14～15 是 16 位键盘位图，16～17 是滚轮。

因为 DBUS 没有帧头,驱动用“连续两帧的摇杆、拨杆和鼠标按键原始值均在合法范围”作为同步判据。同步后按固定 18 字节切帧;某帧校验失败会退回重新同步,并计入 `checksum_errors()`。

**SBUS**:25 字节,`0x0F` 开头,`0x00` 结尾,16 通道各 11 位,范围 353~1695,中值 1024。

## 3. 典型用法

```cpp
Rc rc{uart_remote, RcConfig{RcProtocol::Dbus, std::chrono::milliseconds{100}}};
rc.poll(clock.now());

const RcState remote = rc.state();
if (!rc.is_online(now) || remote.is_fail_safe)
{
    // 进入失控保护
}
const float forward = remote.channel[2];
```

由同一个执行上下文调用 `poll()` 和 `state()`。需要跨任务发布时，任务或 Module 把 `rc.state()` 写入带同步策略的快照。

## 4. CubeMX 前提

| 协议 | 波特率 | 校验 | 说明 |
|---|---|---|---|
| DBUS | 100000 | 8E1 | 多数 RoboMaster 开发板已内置反相 |
| SBUS | 100000 | 8E2 | 信号反相,需要硬件反相器或 UART 反相配置 |

接收机每 14 ms(DBUS)或 7 ms(SBUS)一帧,`poll` 建议放在 1 kHz 任务里。

## 5. 失败语义

| 情况 | 结果 |
|---|---|
| 缓冲不足一帧 | `poll()` 返回 `false` |
| DBUS 未同步 | 丢弃不可能构成完整帧的前缀,返回 `false`,`checksum_errors()` 加一 |
| 帧内 S1/S2 非法 | 退出同步,丢 1 字节重新寻找,`checksum_errors()` 加一 |
| SBus 有帧头但凑不齐帧尾 | 丢掉该窗口,`checksum_errors()` 加一 |
| 连续 5 帧带丢帧/失控标志 | `state().is_frame_lost` / `is_fail_safe` 置位 |
| 超过 `online_timeout` 无帧 | `is_online()` 返回 `false` |

`checksum_errors()` 只反映链路质量,不改变 `poll()` 的返回值,也不参与在线判断。

链路静默时接收机不会发新帧,标志位也不会更新,必须靠 `is_online()` 的超时判断。

## 6. 验证清单

- 上电后 `poll()` 持续返回 `true`,`is_online()` 为真。
- 摇杆打满,`channel` 到达 ±1 附近;回中接近 0。
- S1/S2 三档读数分别为 1/2/3。
- DBUS 鼠标和键盘事件能在 `state()` 中看到。
- 关掉遥控器,100 ms 内 `is_online()` 变 `false`。
- SBUS 拔掉信号线后同样超时;插回自动恢复,不需要重新上电。
