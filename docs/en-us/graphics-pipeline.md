# Graphics pipeline

[Documentation](README.md) · [简体中文](../zh-cn/graphics-pipeline.md)

This document describes the architecture and configurations at the current stage of nicoGPU. Details may change as development progresses.

## 1. Hardware and software responsibilities

| Function | Intended implementation |
|---|---|
| Vertex fetch, VS, TCS/TES, GS, XFB, primitive assembly/restart, multiple viewports, polygon mode, wide rectangular/smooth lines decomposed into triangles, provoking vertex, clipping/culling, depth clip and depth bias | Compute programs in a driver library, following the libagx approach. Points and Bresenham lines are rasterized in hardware |
| Setup and binning | Compute initially; hardware only if performance requires it |
| Triangle/line/point rasterization, stippling, coverage, MSAA and HiZ | Hardware |
| Early/late depth-stencil, depth bounds and depth clamp | Hardware |
| Attribute interpolation | Shader instructions evaluating plane equations |
| Blending, logic operations, dual-source blending, alpha test, dithering and format packing | Shader epilogue plus interlocks |
| Resolve and writeback | Tile-end shader |
| Texture sampling | Hardware; see section 5 |
| Queries, conditional rendering and indirect execution | CP firmware and hardware counters |

## 2. Rasterizer

- The rasterizer design uses 16.8 fixed-point coordinates, a maximum extent of 16K, a ±32K guard band and 64-bit edge functions intended to avoid wraparound.
- Top-left filling, triangle/line/point coverage, stippling and 1×/2×/4× sampling are design requirements. Rectangular/smooth lines are handled by compute decomposition as described in section 1, while Bresenham lines and points use hardware rasterization.
- Target throughput is 2 quads per cycle, reduced to 1 for L and M. Coverage tests operate on 8×8 blocks before quads, with per-tile HiZ in the design.

## 3. Ordered interlocks

The interlock design numbers quads in primitive order and maintains an in-flight scoreboard per pixel in tile memory. `interlock.begin` waits for earlier fragments at the same pixel to release ownership; `interlock.end` releases it. The intended uncontended path does not stall.

Blending, `fragment_shader_interlock` and rasterization-order attachment access share this mechanism. Optional hidden-surface removal (HSR) is planned for a later phase.

## 4. Tile memory

The architectural budget is 512 KB of URAM per core with double buffering by tile. The driver selects tile sizes of 16, 32 or 64 based on attachments. Parameter-buffer overflow triggers a partial flush.

The M configuration has no fixed 512 KB commitment: its initial tile-memory capacity is subject to remaining FPGA resources, as described in [Shader core](shader-core.md).

## 5. Texture unit

The texture-unit design covers the following operations:

- 1D, 2D, 3D, cube and array textures, plus texel buffers; maximum extent 16K.
- Repeat, mirror, clamp-to-edge, clamp-to-border with arbitrary border colors and swizzle, mirror-clamp-to-edge, legacy GL clamp and non-seamless cube addressing.
- Nearest, bilinear, trilinear, up to 16× anisotropic, shadow comparison, gather and min/max filtering. Hardware computes LOD from quad derivatives and applies `minLod` clamping.
- Required formats, sRGB, BC1–7, RGB32 texel buffers and component swizzles.
- Null descriptors return zero; sparse nonresident pages return zero with a residency status code, subject to the precise descriptor/ISA semantics.
- An FP32 datapath throughout; linear and block-tiled image layouts, intended to be exposed through DRM modifiers.

## 6. Shader prologue and epilogue linking

Zink uses dynamic state such as EDS3, dynamic vertex input, dynamic blend equations and color-write enables, together with graphics pipeline libraries (GPL) or shader objects. When vertex fetch and blending run in shaders, these states affect generated code. The linking design follows the Honeykrisp approach:

- Compile small vertex prologues (fetch, format conversion, divisors and legacy attributes), fragment prologues (sample masks and interpolation modes) and fragment epilogues (blending, logic operations, alpha test, dithering, color-write masks and format packing) separately, caching them by a hash of state.
- Assemble the required segments at draw time using fixed register conventions between prologue and body. A fully optimized shader compiled in the background is a possible future optimization.
- Support position-independent code and a defined calling convention across segments.

ABI v0.3 specifies direct fall-through between sequential segments, with relocation patches for explicit calls to shared routines.
