# 着色器核心

[文档目录](README.md) · [English](../en-us/shader-core.md)

本文介绍 nicoGPU 目前阶段的架构与配置情况，后续可能调整。

[GPU 架构框图](architecture.md)

## 1 核心规格

M 配置是 VU9P 上的实际目标配置；L / XL 是架构与仿真口径；L 配置的资源需求超出当前 VU9P 分区容量。M 只缩吞吐与存储，不缩架构功能（ISA、subgroupSize、warp 模型、寄存器模型都与 L 相同）。

| 项目 | XL 配置 | L 配置 | **M 配置（VU9P 目标）** |
|---|---|---|---|
| 分区（SP） | 4 个，每个有独立的调度器、寄存器文件和执行单元 | 同左 | **1 个** |
| Warp | 32 线程（subgroupSize = 32） | 同左 | 同左 |
| 每个 SP 的数据通路 | 32 lane，每条 warp 指令 1 拍完成 | 16 lane，每条 warp 指令分 2 拍 | **16 lane 逻辑宽度；整数 lane 16 条、FP32 物理 lane 4 条（`VALU_NFL=4`，M1 配置），warp 指令按 beat 分多拍**；FP32 lane 可按面积余量升到 8 / 16（NFL 4→16 的 SP 资源测量增加约 39.6K LUT） |
| Warp 槽 | 每个 SP 16 个，每核 64 个，**2048 线程** | 同左 | 每个 SP 16 个，每核 **16 个，512 线程** |
| 向量寄存器文件 | 每个 SP 128KB，动态分配，每线程最多 128 个寄存器，可按 16 位半寄存器寻址 | 同左（容量不减，只是端口变窄） | 同左（128 KB，BRAM） |
| Uniform 寄存器 | 每个 warp 64 个，另有一个标量 ALU | 同左 | 同左 |
| FP32 FMA | 每核 128 个/周期，200 MHz 时 51 GFLOPS | 每核 64 个/周期，26 GFLOPS | **每核 4 个/周期（NFL=4）；100 MHz 时峰值 ≈ 0.8 GFLOPS，目标 200 MHz 时 ≈ 1.6 GFLOPS（估）；NFL=16 时 16 个/周期，200 MHz ≈ 6.4 GFLOPS（估）** |
| SFU / FP64 | 每个 SP 8 lane（1/4 速）/ 2 lane（1/16 速） | 4 lane / 1 lane | **1 lane SFU（M1 配置）/ FP64 暂无，留待后续扩展** |
| L1D / 共享内存 | 每个半核 256KB（URAM），共享内存最大 64KB | 同左 | **L1D 4 KiB（M1 配置，16 组 × 2 路，BRAM），共享内存 64 KB；URAM 化的大 L1D 按后续资源余量确定** |
| L2 | 4 MB URAM、4 slice | 同左 | **板上无 L2（M1 形态，原子在 bridge 里做）；后续视资源余量加 1–2 个 slice（256×4）；L2 命中路径先要流水化（测得 WNS −5.1 ns @10 ns）** |
| 纹理 | 每个半核 1 个单元，每周期 1 个 quad | 同左 | **1 个单元，每周期 1 个 quad（规划中）** |
| 光栅 / 深度模板 | 每核 1 套，每周期 2 个 quad | 每周期 1 个 quad | 每周期 1 个 quad（规划中，面积预算 G = 80K / 160K LUT，估） |
| Tile memory | 每核 512KB（URAM） | 同左 | 视余量，起步按较小容量（URAM，后续确定） |

## 2 SP 流水线

```
取指(L0 I$) → 译码 → 指令缓冲 → 调度(16 个 warp 选 1，GTO 策略) → 读操作数(4 个 bank + 操作数收集器)
  → VALU | SFU | FP64 | 标量 ALU | 分支/同步 | 跨 lane | LSU | TEX | GFX(插值/tile memory/顺序锁)
  → 写回（异步指令用 waitcnt 同步）
```

- 执行掩码由编译器管理（ACO 风格），硬件里没有 IPDOM 栈。
- 寄存器文件用 BRAM 拼成；可选优化是 BRAM 以两倍频率运行，一个 bank 就能 2 读 1 写。

## 3 执行单元与 FPGA 硬件单元的对应

| 单元 | FPGA 实现 | 每核 DSP 估计（XL / L） |
|---|---|---|
| FP32 FMA | 24×24 尾数乘法放进 DSP48E2，其余用 LUT + CARRY8 | 300 / 150 |
| INT32 MUL | 27×18 片段 + DSP 级联 | 384 / 192 |
| INT8 点积 | DSP SIMD 模式 | 64 / 32 |
| SFU | 查表（BRAM）+ 二次插值（DSP） | 128 / 64 |
| FP64 | 多个 DSP 分拍计算 | 80 / 40 |
| 纹理过滤（FP32） | DSP | 256 / 256 |
| 光栅 / 插值 / 深度 | 48 位累加做增量求值 | 100 / 60 |
| 合计 | | **约 1,300 (19%) / 约 800 (12%)** |

## 4 访存子系统（核内）

- 64 位虚拟地址（有效位 48 位）。buffer 访问用"描述符 + 偏移"，硬件做越界检查，**全 0 描述符就是 null 描述符**。
- L1D 写直达、不保证一致性，acquire/release 由编译器插入 `L1 inv` 和 `wb` 实现。
- 原子：32 位和 64 位整数原子在 L2 执行；FP32 原子加是可选项。
- 描述符全部放在内存里（bindless），天然支持 descriptor buffer 和 mutable descriptor。

## 5 着色器 ISA（nicogpu，已确认）

- **寄存器**：v0–v127（向量，32 位，可以按 16 位半字访问）；u0–u63（uniform）；EXEC 执行掩码和特殊寄存器。
- **编码**：主体是 32 位指令，采用 RISC-V 风格的 R/I/S 格式，寄存器号 7 位；纹理和图像指令用 64 位编码。
- **指令类别**：整数和浮点（语义对齐 RV32IMF + Zfh）；64 位寄存器对运算和 FP64；执行掩码和分支；barrier 和内存栅栏；subgroup；访存（global / buffer / shared / 原子 / cache 控制）；纹理（带驻留状态返回位，为稀疏资源预留）；图像；图形（插值、tile memory 读写、`interlock.begin/end`、demote、coverage）；waitcnt。
- **接口定义与工具生成**：ISA 规范文档 + 机器可读的编码表（YAML）。汇编器、反汇编器、功能模型的解码器、编译器的编码器**都从这张表生成**，用于统一各工具对编码的解释。
