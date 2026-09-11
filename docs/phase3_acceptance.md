# Phase 3 验收修正：以 Phase 3.1 官方 SRDF 语义为准

2026-09-11 更新。完整当前结果见 [Phase 3.1 验收](phase3_1_acceptance.md)。

原 Phase 3 的 FCL 距离/穿透、环境管理和 broad-phase 实现已有测试，但只过滤 same-owner
及直接邻接 link，没有使用 Franka 官方 SRDF disable_collisions，属于不完整模型语义。
因此旧 reference link1/link3 collision 和 500/500 random collision 不能继续描述为官方
模型的真实自碰撞结果。原始日志可在历史提交 70910cb 中查阅，不能用作当前语义验收。

FR3 coarse self-collision geometry 必须与同 tag/SHA 的官方 generated SRDF 配套。本次固定
franka_description 2.9.0 / 7aeeddc449edf8d62b594f9e36a81da53e7796f9，原样固化 fr3.srdf，
保留完整23条 pair/reason，当前 link0..link7 生效20对；3条 link8 项保留但不报错。
没有人工猜测/追加 ignore pair，没有修改 radius、local pose、reference q 或 .03 m 膨胀。

更新后的结果：

- 独立 ElementTree → YAML 与 TinyXML2 → 原始 SRDF 一致性检查 mismatch=0。
- reference q 不碰撞，最小 self distance=0.184282052304 m，closest enabled pair=link2/link5。
- 同 seed=20260911 的完整模型500 q：460无自碰撞、40自碰撞，460个实际正距离样本。
- minimum/identity/active set 与 filtered brute force mismatch=0，距离最大误差0。
- 10项 CTest 全通过，compiler/CMake warnings=0；runtime 不加载 mesh 或 SRDF XML。
- benchmark 已按官方 filter 重测，完整数值见 Phase 3.1；旧仅邻接过滤性能不作为当前基准。

生成来源、完整 pair 表及 reason、nearest points/normal、所有测试日志、两模式 benchmark
以及 Git 信息均在 phase3_1_acceptance.md 中记录。SafetyFilter 仍未实现，未进入 Phase 4。
