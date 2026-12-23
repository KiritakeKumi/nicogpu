# 图形管线

[文档目录](README.md) · [English](../en-us/graphics-pipeline.md)

本文介绍 nicoGPU 目前阶段的架构与配置情况，后续可能调整。

## 1 硬件和软件的分工

| 功能 | 放在哪里 |
|---|---|
| 取顶点、VS、TCS/TES、GS、XFB、图元装配和重启、多视口、polygon mode、宽线（矩形线 / 平滑线拆三角形）、provoking vertex、裁剪/剔除、depth clip、depth bias | **compute**（驱动内置库，参照 Asahi 的 libagx）；点和 Bresenham 线由硬件光栅 |
| setup、分箱 | 初版用 compute；性能需要时再改成硬件 |
| 光栅化（三角形、线、点、点画）、覆盖率、MSAA、HiZ | **硬件** |
| 深度/模板（早期和晚期）、depth bounds、depth clamp | **硬件** |
| 属性插值 | shader 里的平面方程插值指令 |
| 混合、逻辑运算、双源混合、alpha test、抖动、格式打包 | **shader 尾声 + 顺序锁** |
| resolve、写回 | tile 结束 shader |
| 纹理采样 | **硬件**（本页 §5） |
| 查询、条件渲染、indirect | CP 固件 + 硬件计数器 |

## 2 光栅器

- 16.8 定点坐标，最大 16K，±32K 保护带；64 位边函数，**不会回绕**。
- 遵守 top-left 填充规则；覆盖三角形、线、点及**点画**，采样模式为 1x/2x/4x。矩形线和平滑线由 compute 拆成三角形，Bresenham 线和点由硬件光栅化。
- 每周期 2 个 quad（L 配置 1 个）；先测 8×8 块，再测 quad；每个 tile 维护 HiZ。

## 3 顺序锁

光栅器按图元顺序给每个 quad 编号；tile memory 维护每像素的在途记分板。`interlock.begin` 会等到同一像素上更早的片元释放后才继续，`interlock.end` 释放。没有冲突时不产生停顿。混合、`fragment_shader_interlock`、光栅顺序附件访问共用这一套机制。可选的 HSR（隐藏面消除）留待后续实现。

## 4 Tile Memory

架构配置为每核 512KB URAM，按 tile 双缓冲；M 配置的初始容量按 FPGA 资源余量确定。tile 尺寸由驱动按附件配置自动选择（16/32/64）；参数缓冲溢出时做部分刷新。

## 5 纹理单元

- 1D/2D/3D/Cube 及各种数组、texel buffer，最大 16K。
- 寻址：repeat、mirror、clamp-edge、clamp-border（**任意边框颜色，带 swizzle**）、mirror-clamp-edge、**旧式 GL clamp**、非无缝 cube。
- 过滤：nearest、双线性、三线性、各向异性（最高 16x）、shadow 比较、gather、min/max 过滤；硬件从 quad 导数计算 LOD，支持 `minLod` 夹取。
- 格式：全部必需格式、sRGB、BC1–7；RGB32 的 texel buffer；分量 swizzle。
- **null 描述符返回 0；稀疏未驻留的页返回 0 并附带驻留状态码。**
- 数据通路全程 FP32；图像布局支持线性和块状 tiled，通过 DRM modifier 对外暴露。

## 6 着色器前导/尾声链接（Zink 的关键）

Zink 大量使用动态状态（EDS3、动态顶点输入、动态混合方程、color write enable 等），还用 GPL 或 shader object 分段编译。在"取顶点和混合都在 shader 里做"的架构下，这些状态会影响 shader 代码本身。做法参照 Honeykrisp：

- **顶点前导**（取顶点、格式转换、divisor、legacy 属性）、**片元前导**（sample mask、插值模式）、**片元尾声**（混合、逻辑运算、alpha test、抖动、color write mask、格式打包）都是**单独编译的小段代码**，按状态做 hash 缓存。
- draw 时由驱动**把各段直接拼起来**，前导和主体之间用固定的寄存器约定传递数据。ABI v0.3 中，顺序段直接落入下一段；显式共享例程调用通过重定位修补调用点。后台编译整体优化版本可作为后续优化。
- 这件事决定了 ISA 需要支持**跨段的调用约定**和**位置无关代码**，由 ISA 与 ABI 共同规定。
