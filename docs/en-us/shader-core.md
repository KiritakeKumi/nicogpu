# Shader core

[Documentation](README.md) · [简体中文](../zh-cn/shader-core.md)

This document describes the architecture and configurations at the current stage of nicoGPU. Details may change as development progresses.

[GPU architecture diagram](architecture.md)

## 1. Core configurations

M is the VU9P target. L and XL are architecture and simulation configurations; L exceeds the capacity of the current VU9P partition. M is intended to reduce throughput and storage while retaining the ISA, subgroup size, warp model and register model. Optional execution units still require device capability checks.

| Item | XL | L | M (VU9P target) |
|---|---|---|---|
| SP partitions | 4, each with its own scheduler, register file and execution units | Same | 1 |
| Warp | 32 threads; subgroup size 32 | Same | Same |
| Datapath per SP | 32 lanes; one warp instruction per cycle in the design model | 16 lanes; two beats per warp instruction | 16 logical integer lanes; 4 physical FP32 lanes (`VALU_NFL=4`, M1 configuration); multiple beats per warp instruction |
| Warp slots | 16 per SP; 64 per core, 2,048 threads | Same | 16 per core, 512 threads |
| Vector register file | 128 KB per SP, dynamically allocated; up to 128 registers per thread, addressable as 16-bit halves | Same capacity, narrower ports | Same capacity, in BRAM |
| Uniform registers | 64 per warp, with a scalar ALU | Same | Same |
| FP32 FMA | 128 per core per cycle; approximately 51 GFLOPS at 200 MHz | 64 per cycle; approximately 26 GFLOPS at 200 MHz | 4 per cycle at NFL=4; approximately 0.8 GFLOPS peak at 100 MHz; estimated 1.6 GFLOPS at the 200 MHz target. NFL=16: estimated 6.4 GFLOPS at 200 MHz |
| SFU / FP64 | 8 / 2 lanes per SP (1/4 and 1/16 rate) | 4 / 1 lanes | 1 SFU lane in the M1 configuration; no FP64 there, deferred to a later phase |
| L1D / shared memory | 256 KB per half-core in URAM; up to 64 KB shared memory | Same | M1 L1D: 4 KiB, 16 sets × 2 ways, BRAM; 64 KB shared memory. Larger URAM L1D depends on area headroom |
| L2 | 4 MB URAM, 4 slices | Same | No L2 in the M1 board configuration; atomics handled by the bridge. Possible later addition of 1–2 slices (256×4). Measured L2 hit-path WNS is −5.1 ns at a 10 ns constraint; pipelining is needed |
| Texture | 1 unit per half-core, 1 quad per cycle | Same | Target: 1 unit, 1 quad per cycle |
| Raster / depth-stencil | 1 set per core, 2 quads per cycle | 1 quad per cycle | Target: 1 quad per cycle; estimated graphics budget 80K / 160K LUT |
| Tile memory | 512 KB per core in URAM | Same | Smaller initial capacity, subject to area headroom |

Increasing M FP32 width from NFL=4 to NFL=16 increased SP utilization by 39.6K LUT in resource measurements. Widths of 8 or 16 are possible design options, subject to area.

## 2. SP pipeline

```text
Fetch (L0 I-cache) → decode → instruction buffer
  → schedule (one of 16 warps, GTO design)
  → operand read (4 banks and operand collector)
  → VALU | SFU | FP64 | scalar ALU | branch/sync | cross-lane | LSU | TEX | GFX
  → writeback (waitcnt for asynchronous completion)
```

GFX covers interpolation, tile-memory operations and interlocks. The compiler manages execution masks; the design has no hardware IPDOM stack. The register file uses BRAM; running BRAM at twice the core frequency for two reads and one write per bank is an optional optimization.

## 3. Mapping execution units to FPGA resources

These are design estimates for XL / L, not synthesized utilization or M budgets.

| Unit | Proposed implementation | Estimated DSPs per core, XL / L |
|---|---|---|
| FP32 FMA | 24×24 mantissa multiply in DSP48E2; remaining logic in LUTs and CARRY8 | 300 / 150 |
| INT32 multiply | 27×18 pieces and cascaded DSPs | 384 / 192 |
| INT8 dot product | DSP SIMD mode | 64 / 32 |
| SFU | BRAM lookup and DSP quadratic interpolation | 128 / 64 |
| FP64 | Multiple DSPs over multiple cycles | 80 / 40 |
| FP32 texture filtering | DSPs | 256 / 256 |
| Raster / interpolation / depth | Incremental evaluation with 48-bit accumulators | 100 / 60 |
| Total (rounded estimate) | | Approximately 1,300 (19%) / 800 (12%) |

## 4. In-core memory subsystem

- 64-bit virtual addresses with 48 significant bits. Buffer accesses use descriptor plus offset and hardware bounds checks; an all-zero descriptor is null.
- L1D is write-through and not guaranteed coherent. The memory design uses compiler-inserted L1 invalidation and writeback operations for acquire/release. Exact ordering requirements belong to the ISA and command specifications.
- The architecture places 32-bit and 64-bit integer atomics in L2; FP32 atomic add is optional. The M1 configuration instead handles atomics in its bridge.
- Memory-resident bindless descriptors are intended to support descriptor buffers and mutable descriptors.

## 5. Shader ISA

- Vector registers `v0`–`v127` are 32-bit and addressable in 16-bit halves; uniform registers are `u0`–`u63`, with EXEC and special control state. Execution control uses EXEC; there is no independent predicate register file.
- The design uses mainly 32-bit instructions with RISC-V-style R/I/S encoding and 7-bit vector register indices; texture/image instructions use 64-bit encodings. Exact encodings belong to the ISA table.
- Instruction families include integer/floating point (drawing on RV32IMF and Zfh), 64-bit register-pair operations, FP64, execution masks, branches, barriers, memory fences, subgroup operations, global/buffer/shared memory, atomics, cache control, texture residency results, image operations, interpolation, tile memory, `interlock.begin/end`, demote, coverage and `waitcnt`. Listing a family is not a claim that every configuration implements it.
- The ISA specification and machine-readable YAML encoding table define the shared basis for assembler, disassembler, model decoder and compiler encoder generation.
