# GPU 架构

[文档目录](README.md) · [English](../en-us/architecture.md)

本文介绍 nicoGPU 目前阶段的架构与配置情况，后续可能调整。

本图展示作者目前使用的 VU9P FPGA 平台上的结构。其他 FPGA 平台的 PCIe、存储控制器、时钟、复位及重配置等部件和连接方式可能不同。

```mermaid
flowchart TB
    subgraph HOST["主机 / Linux"]
        APP["应用 / Vulkan"] --> MESA["Mesa Vulkan / ngv"]
        MESA --> DRM["Linux DRM / nicogpu"]
        RAM["主机内存"]
    end

    subgraph FPGA["FPGA / VU9P"]
        subgraph SHELL["静态外壳"]
            PCIE["PCIe 3.0 x1 / XDMA"]
            BAR["BAR 路由 / AXI 桥"]
            CLK["时钟 / 复位 / SI5381"]
            DFX["DFX 隔离 / 重配置控制"]
            MIG["DDR4 / MIG"]
            PCIE <--> BAR
        end

        subgraph GPU["GPU 可重配置区域"]
            REGS["控制寄存器 / 中断"]
            CP["命令处理器 CP / Ibex RV32"]
            COPY["Copy / DMA 引擎"]
            MMU["GPU MMU / 地址翻译"]
            BRIDGE["访存桥 / 仲裁 / 原子操作"]

            subgraph SP["着色器处理器 SP × 1"]
                WD["工作分派 / Work Distributor"]
                IC["L0 指令缓存"]
                SCHED["指令译码 / Warp 调度"]
                RF["向量 / Uniform 寄存器"]
                EXEC["VALU / SALU / SFU / XLANE"]
                LSU["访存单元 LSU"]
                L1["L1D / 4 KiB"]
                SH["共享内存 / 64 KiB"]
                WD --> SCHED
                IC --> SCHED --> RF
                RF --> EXEC
                RF --> LSU
                LSU <--> L1
                LSU <--> SH
            end

            REGS --> CP
            CP --> WD
            CP --> COPY
            CP <--> BRIDGE
            COPY <--> BRIDGE
            IC <--> BRIDGE
            L1 <--> BRIDGE
            CP -.->|翻译请求| MMU
            LSU -.->|翻译请求| MMU
            IC -.->|翻译请求| MMU
            MMU <--> BRIDGE
        end

        BAR <--> REGS
        BAR <-->|BAR2| BRIDGE
        BRIDGE <-->|AXI| MIG
        BRIDGE <-->|主机访存| PCIE
    end

    DRM <-->|PCIe| PCIE
    PCIE <--> RAM
    MIG <--> DDR["DDR4 / C3"]

    classDef host fill:#e8f0fe,stroke:#5075a8,color:#172b4d
    classDef control fill:#e8f5ef,stroke:#46856a,color:#173d2c
    classDef compute fill:#f0ebfa,stroke:#8064ab,color:#35234d
    classDef memory fill:#fff3db,stroke:#ae843d,color:#513912
    class APP,MESA,DRM,RAM host
    class PCIE,BAR,CLK,DFX,REGS,CP,COPY,WD control
    class IC,SCHED,RF,EXEC,LSU compute
    class MMU,BRIDGE,L1,SH,MIG,DDR memory
```

图中箭头表示主要逻辑通路，虚线表示地址翻译请求；时钟、复位与 DFX 控制面集中列出，省略逐模块控制连线。

- 主机通过 PCIe 提交命令、访问控制寄存器及内存窗口，并接收完成中断。
- 静态外壳提供 PCIe、DDR4 控制器、时钟、复位和 DFX 管理。GPU 位于可重配置区域。
- CP 解析命令并启动工作分派或 Copy / DMA 操作。当前计算配置使用一个 SP，warp 为 32 个线程；整数逻辑通路为 16 lane，FP32 物理通路为 4 lane。
- SP 通过 LSU 访问 L1D 和共享内存。指令取数、全局访存及页表访问经过访存桥，连接 DDR4 C3 或主机内存；地址翻译由 GPU MMU 提供。
- 当前计算路径没有接入 L2、纹理采样和图形固定功能模块。光栅、深度/模板、tile memory 与纹理单元属于后续扩展，见[图形管线](graphics-pipeline.md)。

SP 的执行单元与配置参数见[着色器核心](shader-core.md)。
