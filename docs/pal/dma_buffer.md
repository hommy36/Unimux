# DMA 缓冲区段(H7、F7)

H7/F7 打开 D-Cache 后,DMA 缓冲区要同时满足两件事:<b>物理上能被 DMA 访问</b>,以及<b>与 D-Cache 保持一致</b>。Unimux 把库内部的 DMA 缓冲统一放进 `.dma_buffer` 段,链接脚本提供这一段并落到 DMA 可达的 RAM 即可。

## 1. 默认配置为什么会失败

CubeMX / CubeIDE 给 H7 生成的链接脚本通常只有一块 `RAM`:

```ld
RAM (xrw) : ORIGIN = 0x20000000, LENGTH = 128K   /* DTCM */
```

这是 DTCM,只连 CPU 私有总线。DMA1 / DMA2 / BDMA / MDMA 都访问不到 TCM,于是:

- 缓冲区地址在 `0x2000_xxxx`,DMA 启动后一直 `Busy`,或直接报传输错误;
- 有的外设表现为收不到数据,收到的全是 0;
- 关掉 D-Cache 也不恢复 —— 这是可达性问题,不是一致性问题。

ITCM(`0x0000_0000`)同理,也不能放 DMA 缓冲。

## 2. 库做了什么

`include/unimux/pal/platform/stm32/stm32_series.hpp` 在有 D-Cache 的系列上开出段宏:

```cpp
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
#define UNIMUX_DMA_BUFFER_SECTION __attribute__((section(".dma_buffer")))
#endif
```

UART / SPI / I2C 的 DMA 暂存缓冲、PWM 流式输出的比较值数组都挂这个宏,并按缓存行对齐:

```cpp
alignas(CACHE_LINE_SIZE) std::uint8_t dma_rx[MAX_INSTANCES][STM32UART::DMA_RX_SIZE] UNIMUX_DMA_BUFFER_SECTION;
```

运行期按 32 字节缓存行做维护,收发两个方向都覆盖:

- 接收:DMA 写完后 `SCB_InvalidateDCache_by_Addr`,丢掉缓存里的旧行再读数;
- 发送:`SCB_CleanDCache_by_Addr`,把 CPU 写的数据推回 RAM 再让 DMA 读;
- 长度统一向上取整到缓存行。

没有 D-Cache 的系列(F0-F4、G0/G4、L0-L5、C5、H5、U5、U0)宏展开为空,缓冲留在普通 `.bss`,链接脚本不用改。

## 3. 链接脚本要加的东西

GNU ld 的最小改动:新开一块 DMA 可达的 RAM 区域,再加一个输出段。下面以 AXI SRAM(D1)为例:

```ld
MEMORY
{
  DTCM   (xrw) : ORIGIN = 0x20000000, LENGTH = 128K
  RAM_D1 (xrw) : ORIGIN = 0x24000000, LENGTH = 512K
}

SECTIONS
{
  .dma_buffer (NOLOAD) :
  {
    . = ALIGN(32);
    __dma_buffer_start__ = .;
    KEEP(*(.dma_buffer))
    KEEP(*(.dma_buffer.*))
    . = ALIGN(32);
    __dma_buffer_end__ = .;
  } > RAM_D1
}
```

四个要点:

1. <b>必须有这条输出段</b>。只定义宏而不在链接脚本里引用 `.dma_buffer`,输入段会变成孤儿段被塞进默认区域,大概率还是落在 DTCM。
2. <b>区域必须是 DMA 可达的 RAM</b>(见下一节的表),写进 DTCM 区域等于没改。
3. <b>起始和大小按 32 字节对齐</b>(上面的 `ALIGN(32)`),否则 clean / invalidate 会波及相邻数据。
4. `KEEP` 是给 `-Wl,--gc-sections` 用的:变量被代码引用时本来也会保留,加上更稳。

段用了 `(NOLOAD)`,不占 flash 镜像,但启动代码也不会自动清零。库在这几块缓冲上都是<b>先写后读</b>,不清零是安全的;如果你把带初值的对象放进同段,要么自己在启动代码里清零 `__dma_buffer_start__` 到 `__dma_buffer_end__`,要么去掉 `(NOLOAD)`。

Keil / IAR 不需要 GNU 语法:把同名段放进 D1 或 D2 的 RAM 块(scatter 文件 / icf 文件),同样保持 32 字节对齐。

## 4. 放到哪块 RAM

| 区域 | 起始地址 | 谁能访问 | 能不能放 DMA 缓冲 |
|---|---|---|---|
| ITCM | `0x0000_0000` | 仅 CPU | 不能 |
| DTCM | `0x2000_0000` | 仅 CPU | 不能 |
| AXI SRAM(D1) | `0x2400_0000` | CPU、DMA1/DMA2、MDMA | 常用首选 |
| SRAM1/2/3(D2) | `0x3000_0000` 起 | CPU、DMA1/DMA2 | 可以 |
| SRAM4(D3) | `0x3800_0000` | CPU、BDMA | 只有走 BDMA 的通道才用 |
| Backup SRAM | `0x3880_0000` | CPU、BDMA | 一般不放 |

选择依据是<b>由哪个 DMA 引擎搬运</b>:UART / SPI / I2C / TIM 走 DMA1 或 DMA2,缓冲放 AXI SRAM 或 SRAM1/2/3;只有挂在 D3 的 BDMA 通道才需要 SRAM4。各区域的容量按具体型号查参考手册,上表只固定起始地址。

## 5. 缓存一致性的两条路

<b>方案 A(默认):段保持可缓存,由库做维护。</b> 库已经按缓存行 clean / invalidate,条件是缓冲起始地址 32 字节对齐、长度按行取整 —— 这两点库内的 `alignas` 和取整逻辑已经保证。你自己交给 DMA 的缓冲要按同样规则处理,不能只给指针。

<b>方案 B:用 MPU 把这段配成 Non-cacheable。</b> 之后一致性问题消失,库里的维护调用变成空操作,仍然安全:

```c
MPU_Region_InitTypeDef mpu = {0};
HAL_MPU_Disable();
mpu.Enable           = MPU_REGION_ENABLE;
mpu.Number           = MPU_REGION_NUMBER0;
mpu.BaseAddress      = 0x24000000U;              /* .dma_buffer 所在区起点 */
mpu.Size             = MPU_REGION_SIZE_32KB;     /* 覆盖整段,且是 2 的幂 */
mpu.SubRegionDisable = 0x00U;
mpu.TypeExtField     = MPU_TEX_LEVEL0;
mpu.AccessPermission = MPU_REGION_FULL_ACCESS;
mpu.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
mpu.IsShareable      = MPU_ACCESS_SHAREABLE;
mpu.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
mpu.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
HAL_MPU_ConfigRegion(&mpu);
HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
SCB_EnableDCache();                              /* MPU 配好之后再开 D-Cache */
```

MPU 区域的<b>起始地址必须按区域大小对齐</b>,大小是 2 的幂(最小 32 字节)。所以最省事的做法是把 `.dma_buffer` 放在某块 RAM 的起始处,区域大小取覆盖它的最小 2 的幂;段落在区域中间时要么调整布局,要么退回方案 A。

两种方案都<b>不改变可达性</b>:段放进 DTCM 再配 non-cacheable 依然 DMA 访问不到。

## 6. 验证

先看输出段落在哪:

```bash
grep -A3 '\.dma_buffer' build/*.map
arm-none-eabi-nm --numeric-sort build/*.elf | grep -i dma_rx
```

地址应是 `0x24xx_xxxx`(AXI SRAM)或 `0x30xx_xxxx`(SRAM1/2/3);出现 `0x2000_xxxx` 说明段没生效或落进了 DTCM。

排查顺序:

1. <b>DMA 完全不搬</b>:先看段地址。地址在 TCM,或者链接脚本根本没有 `.dma_buffer` 输出段。
2. <b>关 D-Cache 正常、开 D-Cache 出错</b>:一致性问题。确认缓冲在维护覆盖范围内;自己申请的缓冲是否漏了 clean / invalidate。
3. <b>只有接收错、发送正常</b>:少了一次 invalidate,或 invalidate 的长度小于 DMA 实际写入的长度。
4. <b>偶发错位或相邻变量被改</b>:对齐不足 32 字节,clean / invalidate 覆盖到了隔壁的缓存行。

## 7. 常见坑

- `malloc` / `new` 拿到的内存在堆里,默认堆也在 DTCM;要么改用静态缓冲,要么把堆整体挪到 D1。
- 只改链接脚本、不加 MPU,却把缓冲当成 non-cacheable 用 —— 实际仍是可缓存,漏一次 clean 就会读到旧数据。
- 把 DMA 描述符(链表模式)和缓冲分开放,只保证了一个 —— 描述符同样要被 DMA 读,也得在可达 RAM 里。
- F4 的 CCM RAM(`0x1000_0000`)同样不能 DMA 访问;它不在默认段里,只有手动放置时才会踩到。

## 8. 相关页面

- [uart.md](uart.md):DMA + IDLE 接收的配置前提;
- [spi.md](spi.md)、[i2c.md](i2c.md):共用 `.dma_buffer` 暂存区;
- [ws2812.md](../device/ws2812.md):PWM 比较值缓冲走同一个段;
- [platform.md](platform.md):后端装配与系列宏。
