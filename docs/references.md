# References

English | [日本語](references.ja.md)

This document lists the literature and software that COARIA's algorithms refer to. The main text ([algorithms.md](algorithms.md) and others) cites them by the number `[n]`.

## Contents

<!-- toc:start -->
- [1. List](#1-list)
  - [AGX Terrain (Algoryx)](#agx-terrain-algoryx)
  - [OPERA (Public Works Research Institute, a National Research and Development Agency)](#opera-public-works-research-institute-a-national-research-and-development-agency)
  - [Standard methods](#standard-methods)
  - [Works for comparison](#works-for-comparison)
  - [Signal formats of the machine I/O example](#signal-formats-of-the-machine-io-example)
- [2. Where COARIA uses them](#2-where-coaria-uses-them)
<!-- toc:end -->

## 1. List

### AGX Terrain (Algoryx)

**[1]** M. Servin, T. Berglund, S. Nystedt, "A multiscale model of terrain dynamics for real-time earthmoving simulation", *Advanced Modeling and Simulation in Engineering Sciences*, 8, Article 11, 2021. doi:[10.1186/s40323-021-00196-3](https://doi.org/10.1186/s40323-021-00196-3) (CC BY 4.0). Preprint: arXiv:[2011.00459](https://arxiv.org/abs/2011.00459) (v2, 2021-05-15).

- Used for: the structure in which a height field is the soil ledger, only the soil in the active zone in front of the cutting edge becomes particles, and it returns to the terrain when it comes to rest; the tool defined by the cutting edge, the top edge and the cutting direction; collapse of slopes steeper than the angle of repose (avalanching).

**[2]** Algoryx Simulation AB, *AGX Dynamics User Manual*, chapter "AGX Terrain" (agxTerrain), AGX Dynamics 2.50.0.0. https://www.algoryx.se/documentation/complete/agx/html/doc/UserManual/source/agxTerrain.html

- Used for: the description of an implementation of the same structure as [1]. Solid cells become dynamic mass (soil particles), and soil that approaches a steady state returns to the terrain (merge). The tool is the shovel (cutting edge, top edge, cutting direction).

### OPERA (Public Works Research Institute, a National Research and Development Agency)

OPERA stands for Open Platform for Earthwork with Robotics and Autonomy [3]. OperaSim has an AGX Dynamics version (OperaSim-AGX) and a PhysX version (OperaSim-PhysX).

**[3]** G. Yamauchi, D. Endo, H. Suzuki, T. Hashimoto, "Proposal of an Open Platform for Autonomous Construction Machinery Development", *Proceedings of the 40th International Symposium on Automation and Robotics in Construction (ISARC 2023)*, Chennai, pp. 186–191, 2023. doi:[10.22260/ISARC2023/0027](https://doi.org/10.22260/ISARC2023/0027)

- Used for: the overall structure of OPERA and the idea of the simplified soil model of the PhysX version.

**[4]** D. Endo, Y. Matsusaka, G. Yamauchi, T. Hashimoto, "Research on an Open Source Physical Simulator for the Autonomous Construction Machinery Development", *Proceedings of the 41st ISARC (ISARC 2024)*, pp. 1303–1306, 2024. https://www.iaarc.org/publications/fulltext/168_ISARC_2024_Paper_312.pdf

- Used for: the soil of the PhysX version. Volume is taken from the terrain and turned into particles, and the volume is returned when they go back.

**[5]** 遠藤大輔, 松坂要佐, 山内元貴, 橋本毅, 「自動建設ロボット開発のためのオープンソース型物理シミュレータの研究」, 日本建設機械施工協会（JCMA）のシンポジウム 2023, 論文 39, pp. 1–6. https://jcmanet.or.jp/bunken/symposium/2023/ronbun39.pdf (D. Endo, Y. Matsusaka, G. Yamauchi, T. Hashimoto, "Research on an open-source physical simulator for the development of autonomous construction robots", Japan Construction Machinery and Construction Association (JCMA) symposium 2023, paper 39, pp. 1–6; title in Japanese.)

- Used for: the detailed version of [4]. The volume where the bucket overlaps the terrain is removed from the height field and particles of the same volume are created; particles that stop on the terrain are returned to the height field.

**[6]** Public Works Research Institute (PWRI), OperaSim-PhysX, GitHub repository, main, Apache-2.0 (Copyright 2022 Public Works Research Institute, Japan). https://github.com/pwri-opera/OperaSim-PhysX . Manual sources: https://github.com/pwri-opera/OperaSim-PhysX-doc

- Used for: an implementation that moves soil between a height field and rigid grains. Rigid grains are created when the bucket touches the terrain, and grains that have stopped are returned to the height field. Slope collapse is thermal erosion (8-neighborhood).

**[7]** Public Works Research Institute (PWRI), OperaSim-AGX, GitHub repository, main, Apache-2.0 (Copyright 2022 Public Works Research Institute, Japan). https://github.com/pwri-opera/OperaSim-AGX . Manual sources: https://github.com/pwri-opera/OperaSim-AGX-doc

- Content: the version of OperaSim that uses AGX Terrain [1][2]. The bucket is configured as a shovel (top edge, cutting edge, cutting direction).

### Standard methods

**[8]** F. K. Musgrave, C. E. Kolb, R. S. Mace, "The synthesis and rendering of eroded fractal terrains", *Computer Graphics (SIGGRAPH '89)*, 23(3), pp. 41–50, 1989. doi:[10.1145/74334.74337](https://doi.org/10.1145/74334.74337)

- Used for: thermal erosion. Part of the height difference that exceeds the angle of repose (talus angle) is moved to the lower side.

**[9]** W. J. M. Rankine, "On the Stability of Loose Earth", *Philosophical Transactions of the Royal Society of London*, 147, pp. 9–27, 1857. doi:[10.1098/rstl.1857.0003](https://doi.org/10.1098/rstl.1857.0003)

- Used for: the passive earth pressure coefficient $K_p = (1+\sin\varphi)/(1-\sin\varphi)$.

**[10]** A. M. Andrew, "Another efficient algorithm for convex hulls in two dimensions", *Information Processing Letters*, 9(5), pp. 216–219, 1979. doi:[10.1016/0020-0190(79)90072-3](https://doi.org/10.1016/0020-0190(79)90072-3)

- Used for: the convex hull of the tool cross-section.

**[11]** G. Klár, T. Gast, A. Pradhana, C. Fu, C. Schroeder, C. Jiang, J. Teran, "Drucker-Prager Elastoplasticity for Sand Animation", *ACM Transactions on Graphics*, 35(4), 2016. doi:[10.1145/2897824.2925906](https://doi.org/10.1145/2897824.2925906)

- The method of `MPM.Sand` of Genesis 1.5.0. COARIA only calls it.

**[12]** Y. Hu, Y. Fang, Z. Ge, Z. Qu, Y. Zhu, A. Pradhana, C. Jiang, "A moving least squares material point method with displacement discontinuity and two-way rigid body coupling" (MLS-MPM), *ACM Transactions on Graphics*, 37(4), 2018. doi:[10.1145/3197517.3201293](https://doi.org/10.1145/3197517.3201293)

- Like [11], the method of Genesis' MPM solver.

### Works for comparison

**[13]** A. R. Reece, "Paper 2: The Fundamental Equation of Earth-Moving Mechanics", *Proceedings of the Institution of Mechanical Engineers, Conference Proceedings*, 179(6), pp. 16–22, 1964. doi:[10.1243/PIME_CONF_1964_179_134_02](https://doi.org/10.1243/PIME_CONF_1964_179_134_02)

- The Fundamental Earthmoving Equation (FEE) for cutting resistance; [1] uses it for the wedge shape. COARIA's digging resistance `wedge` uses it in a simplified form; `simple` is a provisional formula and does not use it ([algorithms.md §1.9](algorithms.md#19-simple-reaction-force)).

**[16]** S. B. Savage, K. Hutter, "The motion of a finite mass of granular material down a rough incline", *Journal of Fluid Mechanics*, 199, pp. 177–215, 1989. doi:[10.1017/S0022112089000340](https://doi.org/10.1017/S0022112089000340)

- Used in: the flow of the payload in a tipped bed (algorithms.md §1.11).

**[17]** Caterpillar, "Earthwork Volumes: Reference Tables", web page. <https://www.cat.com/en_US/articles/ci-articles/earthwork-volumes-reference-tables.html>

- Used in: the swell of firm soil of the material `soil`, 1.25 (algorithms.md §1.12). The table has 1900 to 2020 kg/m³ in place and 1510 to 1600 kg/m³ loose for earth.

**[18]** Table of the coefficient of traction for tires and tracks, in: ENCE 420, lecture notes, chapter 6, PDF. <http://assakkaf.com/Courses/ENCE420/Lectures/Chapter6.pdf>

- Used in: the friction of wheels and tracks with `--ground-grip soil` (manual.md §6.8). COARIA's values come from these notes; the original source of the table was not checked.

### Signal formats of the machine I/O example

**[14]** Danfoss, "PVE Series 4 for PVG 32/100/120 and PVHC, Technical Information", BC152886484010en-000910, April 2020.

- Used for: the command of the electro-hydraulic valve actuator in section "PVE Control": the voltage ratio U<sub>S</sub>/U<sub>DC</sub> (neutral 0.5, P→A 0.5 to 0.25, P→B 0.5 to 0.75) or the PWM duty cycle (neutral 50 %, A 25 %, B 75 %; recommended PWM frequency above 1 kHz for PVEA/H/S/U). The valve channels of `wl_ecu_example` use the duty cycle ([machine_io.md §4.1](machine_io.md#41-ecu-example-wl_ecu_exampleyaml-valve-pwm-duty--and-j1939-accelerator-)).

**[15]** FMS-Standard, "FMS-Standard description", version 02.00, 2010-11-11.

- Used for: SAE J1939 SPN 91 "Accelerator Pedal Position 1" in EEC2 (PGN 61443 = 0xF003), 0 to 100 %, 0.4 %/bit, offset 0, byte 2. Used by `accel_pedal_pct` of `wl_ecu_example` and its example CAN frame.

## 2. Where COARIA uses them

Details are in [algorithms.md §12](algorithms.md#12-references).

| Part of COARIA | References | Relation |
|---|---|---|
| Structure in which the height field is the soil ledger and only the soil the tool moves becomes dynamic soil (T0 → T1 → T2) | [1][2], [6] ([3][5]) | Referred to. The height field is 2D only; there are no voxels and no compaction |
| Defining the tool by the cutting edge and the top edge | [1][2] | Referred to. The cross-section shape is a convex hull ([10]) |
| Cutting (removing the columns that overlap the tool outline) | [1][2] | Simplified (no failure wedge) |
| Rigid grain pool (grains are created near the cutting edge and returned to the height field when they land and come to rest) | [1][2], [6] ([4][5]) | Referred to. The grains are representative grains; the counts and thresholds are COARIA's values |
| Particle mode (`region`, `cut`, MPM) | [1][2]. Solver: [11][12] (Genesis) | Simplified. The active zone is not a failure wedge but a fixed box or the cut volume |
| Angle-of-repose relaxation (4-neighborhood) | [8]. Same kind: avalanching of [1], thermal erosion of [6] | Follows the thermal erosion method of [8] |
| Passive earth pressure | [9] | Uses the formula as is. How it is applied to the bucket is COARIA's approximation |
| Flow of the payload in a tipped bed | [16] | Simplified: only along the bed, one speed per row; the friction angles are not calibrated |
| Firm soil (`--pile-soil firm`): swell of `soil` | [17] | A typical value. The two heights per cell, the angle and the cohesion are COARIA's own choices, not calibrated |
| Friction of wheels and tracks by soil (`--ground-grip soil`) | [18] | Typical values: firm ground from the row "dry clay loam", loose `crushed_stone` from "wet sand and gravel". Loose `soil` is assumed, between "wet clay loam" and "loose dry sand". Not calibrated |
| Cutting resistance and fill resistance (`--resistance simple`) | — | COARIA's provisional formula. Neither the FEE ([13]) nor the aggregate rigid body of [1][2] |
| Soil wedge in front of the tool (`--resistance wedge`) | [13] | Simplified, uncalibrated soil values. In the kinematic motion model the force is only logged. In the dynamic motion model it is available for `cad_wl`, `cad_backhoe`, `cad_backhoe20` and `cad_dozer`, and acts on the machine |
| Capacity, tool modes, pushing, spillage, wheel support, cohesion between grains | — | COARIA's own approximations (values are provisional) |
| Raw signal formats of the example machine I/O profile `wl_ecu_example` | [14][15] | The valve duty cycle and the accelerator pedal position follow [14] and [15]. The example corresponds to no particular machine; the other values are invented |
