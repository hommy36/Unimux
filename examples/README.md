# examples

最小装配示例:`unimux_example` 用 `find_package` 消费已安装的 unimux,链接主机 OS 后端,搭出一个完整的运行时:两个周期任务、一个采样通道、两个健康源、看门狗与安全状态回调。

应用代码只使用 `unimux/system/runtime.hpp` 与 `unimux/pal/ports/watchdog.hpp`,不出现任何 RTOS 调用。固件工程把 `unimux::system_host` 换成自己的 OS 后端即可。

## 构建

先安装 unimux,再配置本目录:

```powershell
cmake --install <unimux 构建目录> --prefix <安装前缀>
cmake -S examples -B <构建目录> -G Ninja -DCMAKE_PREFIX_PATH=<安装前缀>
cmake --build <构建目录>
```

## 运行时形状

| 组成 | 周期 | 期限 | 优先级 |
|---|---|---|---|
| `control` | 20 ms | 100 ms | 3 |
| `telemetry` | 50 ms | 200 ms | 1 |
| 监督任务 | 10 ms | — | 4 |
| 安全任务 | 按需 | — | 5 |

看门狗只有在全部业务任务都在期限内时才喂狗;超期与健康故障都只置位并唤醒安全任务,真正的安全动作由安全任务执行。

主机上线程调度粒度在十毫秒量级,示例的周期与期限都取得比它宽。板上按真实的控制周期收紧即可。
