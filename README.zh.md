## nicoGPU



一个开源GPU项目，目前的设计目标是实现 Vulkan 1.4 并通过CTS认证 并在其之上支持 Zink （OpenGL 4.6）

如果可以的话 也可能考虑在彻底完成后申请 VK_DRIVER_ID （不过看上去需要给 Khronos 交会员费）

已经实现 fp32 / int32 的运算，已经实现的部分可以通过  Vulkan dEQP 测试. 

图形部分仍在施工中，在里程碑完成之前不会接收来自外部的Pull requests.

目前并没有真实硬件（正在寻求 GlobalFoundries 180nm的流片测试），推荐使用 AMD Virtex UltraScale+ VU19P / VU13P / VU9P 来运行，如果你只是想启动某一部分那可以自选FPGA.

不过，无论选择何种都需要你的FPGA有DDR或者HBM用来充当显存，暂时并没有设计统一内存（UMA）的想法.



对于这个GPU，我还设计了一个指令集，是在RV32IMF的基础上设计的（虽然可能已经不像是了），最开始并没有想好叫什么名字所以用xgpu代称，后来决定直接使用nicogpu ISA（

ISA文档：https://imagination.niconiconi.us/docs/NoitaniGami%20GPU/Xgpu%20ISA/v0.1/



以及对于这个GPU的第一个版本，目前代号为 Heathcliff



项目相关组件：

RTL （本目录）

mesa ：https://github.com/KiritakeKumi/nicogpu-mesa

firmware：https://github.com/KiritakeKumi/nicogpu-firmware

这颗GPU的内部固件在一个 rv32 的 RISC-V 控制器 ibex（https://github.com/lowrisc/ibex）的基础上实现

内核模块：https://github.com/KiritakeKumi/nicogpu-module



受人手限制，部分设计使用 Anthropic Claude 系列模型完成（


## 许可证

Copyright (c) 2026 Kiritake Kumi.

`gpu/`、`shell/`、`proto/` 中的 RTL、testbench、脚本和测试向量采用双许可：`CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial`。

- 开源：CERN Open Hardware Licence Version 2 - Strongly Reciprocal，见 [LICENSE](LICENSE)。
- 商业：如需在不履行 CERN-OHL-S-2.0 义务的情况下分发这些内容或由其制成的产品，需要另行取得书面许可，见 [LICENSE-COMMERCIAL.md](LICENSE-COMMERCIAL.md)。

源码位置（Source Location）：https://github.com/KiritakeKumi/nicogpu

第三方组件（例如 lowRISC Ibex、AMD/Xilinx IP）仍适用各自的许可证。`shell/si/*.mem` 是厂商工具的输出，不在上述两种许可的范围内。

截至提交 `bd2070f`（含）的快照以 GPL-3.0-only 发布，仍可按该许可证使用。

其余组件：

- [nicogpu-module](https://github.com/KiritakeKumi/nicogpu-module)（内核模块）：`GPL-2.0-only`；共享头文件与 core 辅助代码为 `GPL-2.0-only OR MIT`
- [nicogpu-firmware](https://github.com/KiritakeKumi/nicogpu-firmware)：`GPL-2.0-only OR LicenseRef-NICOWORKS-Commercial`
- [nicogpu-mesa](https://github.com/KiritakeKumi/nicogpu-mesa)（`nicogpu` 分支）：MIT
