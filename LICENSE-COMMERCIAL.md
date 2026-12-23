# Commercial Licensing for `nicogpu`

Copyright (c) 2026 Kiritake Kumi. All rights reserved.

`nicogpu` is dual-licensed: an open-source licence for everyone, and a separate commercial licence from the copyright holder.

## 1. Open-source licences

Files marked `SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial` (RTL, FPGA projects, specifications, verification environment, models and generator tools) may be used under the CERN Open Hardware Licence Version 2 - Strongly Reciprocal (full text: `LICENSE` in the RTL repository, or `LICENSES/CERN-OHL-S-2.0.txt`). If you convey modified source, or products made from it, you must meet its source-disclosure obligations. Private study and modification that you do not convey do not require publication.

Other parts keep their own licences, as stated in each file:

- CP firmware: `GPL-2.0-only OR LicenseRef-NICOWORKS-Commercial`
- Linux kernel driver: `GPL-2.0-only` (shared headers and userspace tools: `GPL-2.0-only OR MIT`)
- Mesa Vulkan driver and compiler: `MIT`

## 2. Commercial licence

You need a separate written commercial licence if you want to convey the covered files, or products containing them, without meeting the CERN-OHL-S-2.0 obligations (or, for the CP firmware, the GPL-2.0 obligations), for example:

- a closed-source ASIC, SoC or chiplet that includes `nicogpu`;
- a proprietary FPGA bitstream or hardware product that you ship without releasing the source that CERN-OHL-S-2.0 requires;
- modified CP firmware distributed without its source.

Engineering support, customisation, warranty or indemnity exist only if a written agreement says so.

## 3. Not covered by the commercial licence

A commercial licence covers only material whose copyright the licensor holds or may sublicense. It grants nothing for third-party components, which stay under their own terms, including: lowRISC Ibex (Apache-2.0), Berkeley SoftFloat (BSD-3-Clause), AMD/Xilinx IP and primitives (AMD licence terms), Mesa and Khronos files, and vendor tool output. Obtaining those rights is your responsibility.

Snapshots previously published under other licences remain available under those licences.

## 4. Contact

- Copyright holder: Kiritake Kumi
- Email: root@niconiconi.us
- Repository: https://github.com/KiritakeKumi/nicogpu

Please describe the target product (FPGA / ASIC / SoC), configuration and deployment scope.
