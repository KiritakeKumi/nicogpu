# GPU architecture

[Documentation](README.md) · [简体中文](../zh-cn/architecture.md)

This document describes the architecture and configurations at the current stage of nicoGPU. Details may change as development progresses.

This diagram shows the structure on the VU9P FPGA platform currently used by the author. Other FPGA platforms may use different PCIe interfaces, memory controllers, clock and reset circuitry, reconfiguration components, and connections.

```mermaid
flowchart TB
    subgraph HOST["Host / Linux"]
        APP["Applications / Vulkan"] --> MESA["Mesa Vulkan / ngv"]
        MESA --> DRM["Linux DRM / nicogpu"]
        RAM["Host memory"]
    end

    subgraph FPGA["FPGA / VU9P"]
        subgraph SHELL["Static shell"]
            PCIE["PCIe 3.0 x1 / XDMA"]
            BAR["BAR routing / AXI bridge"]
            CLK["Clock / reset / SI5381"]
            DFX["DFX isolation / reconfiguration control"]
            MIG["DDR4 / MIG"]
            PCIE <--> BAR
        end

        subgraph GPU["GPU reconfigurable region"]
            REGS["Control registers / interrupts"]
            CP["Command processor / Ibex RV32"]
            COPY["Copy / DMA engine"]
            MMU["GPU MMU / address translation"]
            BRIDGE["Memory bridge / arbitration / atomics"]

            subgraph SP["Shader processor / SP x 1"]
                WD["Work distributor"]
                IC["L0 instruction cache"]
                SCHED["Decode / warp scheduling"]
                RF["Vector / uniform registers"]
                EXEC["VALU / SALU / SFU / XLANE"]
                LSU["Load-store unit / LSU"]
                L1["L1D / 4 KiB"]
                SH["Shared memory / 64 KiB"]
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
            CP -.->|Translation| MMU
            LSU -.->|Translation| MMU
            IC -.->|Translation| MMU
            MMU <--> BRIDGE
        end

        BAR <--> REGS
        BAR <-->|BAR2| BRIDGE
        BRIDGE <-->|AXI| MIG
        BRIDGE <-->|Host access| PCIE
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

Arrows show the main logical paths; dashed arrows represent address-translation requests. Clock, reset and DFX controls are grouped together, with individual control connections omitted.

- The host submits commands, accesses control registers and memory windows, and receives completion interrupts through PCIe.
- The static shell provides PCIe, DDR4 controllers, clocks, resets and DFX management. The GPU resides in the reconfigurable region.
- The command processor starts work distribution or Copy / DMA operations. The current compute configuration uses one SP with 32-thread warps, 16 logical integer lanes and 4 physical FP32 lanes.
- The LSU accesses L1D and shared memory. Instruction fetches, global memory operations and page-table accesses pass through the memory bridge to DDR4 C3 or host memory; the GPU MMU provides address translation.
- L2, texture sampling and fixed-function graphics are not connected to this compute path. Rasterization, depth/stencil, tile memory and texture units are future extensions; see [Graphics pipeline](graphics-pipeline.md).

See [Shader core](shader-core.md) for execution units and configuration parameters.
