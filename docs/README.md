# unimux

\htmlonly
<div class="ux-hero">
  <p class="ux-hero-sub">RoboMaster 平台库，按依赖方向分六层：Core、Algorithm、Pal、Device、Module、System。</p>
  <div class="ux-hero-meta">
    <span class="ux-chip">六层分层</span>
    <span class="ux-chip">C++20</span>
    <span class="ux-chip">零异常 · 零 RTTI</span>
  </div>
</div>
\endhtmlonly

\htmlonly
<div class="ux-grid">
  <div class="ux-card">
    <h3 class="ux-card-title">Core</h3>
    <p class="ux-card-desc">各层共享的值类型和错误通道，不含 IO、任务、设备知识和时间来源。</p>
    <a class="ux-card-link" href="core.html">Core 概览 →</a>
  </div>
  <div class="ux-card">
    <h3 class="ux-card-title">Algorithm</h3>
    <p class="ux-card-desc">纯计算层：输入数值，输出数值，不读时钟、不访问设备、不做内存分配。</p>
    <a class="ux-card-link" href="algorithm.html">Algorithm 概览 →</a>
  </div>
  <div class="ux-card">
    <h3 class="ux-card-title">Pal</h3>
    <p class="ux-card-desc">平台无关契约（Ports）与 STM32 实现（Platform）分两层，后端可切换。</p>
    <a class="ux-card-link" href="pal.html">Pal 说明 →</a>
  </div>
  <div class="ux-card">
    <h3 class="ux-card-title">Device</h3>
    <p class="ux-card-desc">芯片驱动与协议：依赖 Core、Algorithm 与 Pal/Ports，不出现平台宏、不 include HAL 头。</p>
    <a class="ux-card-link" href="device.html">Device 层结构 →</a>
  </div>
  <div class="ux-card">
    <h3 class="ux-card-title">Module</h3>
    <p class="ux-card-desc">可直接装配的功能模块：执行器控制律与姿态解算。</p>
    <a class="ux-card-link" href="module.html">Module 层 →</a>
  </div>
  <div class="ux-card">
    <h3 class="ux-card-title">System</h3>
    <p class="ux-card-desc">跨模块的运行时服务：数据通道、故障汇总、参数仓库、OS 适配与采样调度。</p>
    <a class="ux-card-link" href="system.html">System 层 →</a>
  </div>
</div>
\endhtmlonly

## 依赖方向

- Core 不依赖任何层，是所有层的地基。
- Algorithm、Pal/Ports、System 只依赖 Core。
- Device 依赖 Core、Algorithm 与 Pal/Ports，不认识具体平台实现。
- Module 依赖 Algorithm 与 Device，组合出可直接装配的功能。
- Pal/Platform 是 Ports 契约的 STM32 实现，允许使用 CMSIS/HAL。

## 模块索引

@subpage algorithm

@subpage core

@subpage device

@subpage module

@subpage pal

@subpage system
