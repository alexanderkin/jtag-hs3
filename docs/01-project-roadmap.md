# Xilinx JTAG-HS3 调试器全流程开发方案

本文档定义了从需求确认、原理图设计、PCB 版图、制板贴片、硬件调试、EEPROM 烧录到 FPGA 实机验证的完整工程交付流程、阶段验收标准与风险控制措施。

---

## 1. 全流程总览

```mermaid
flowchart LR
    P0["Phase 0\n仓库初始化与方案设计"] --> P1["Phase 1\n需求冻结与器件定型"]
    P1 --> P2["Phase 2\n原理图设计与评审"]
    P2 --> P3["Phase 3\n4层PCB设计与DFM"]
    P3 --> P4["Phase 4\n打样贴片与冒烟测试"]
    P4 --> P5["Phase 5\nEEPROM烧录与实机验证"]
    P5 --> P6["Phase 6\n外壳结构与量产归档"]
```

---

## 2. 分阶段执行计划与交付物

### Phase 0：项目初始化与架构规划（当前已完成）
- **目标**：搭建规范的 Git 硬件工程仓库，完成系统级方案论证、芯片选型及硬件设计规格书编写。
- **交付物**：
  - Git 仓库初始化与标准目录结构
  - 全流程开发方案 (`docs/01-project-roadmap.md`)
  - 详细硬件设计规格书 (`docs/02-hardware-design-spec.md`)

---

### Phase 1：需求冻结与 EDA 工具链确认
- **目标**：与需求方对齐所有不可逆的设计边界，避免原理图和 PCB 返工。
- **需确认的关键决策项**：
  1. **EDA 工具选型**：
     - **KiCad 8/9（推荐）**：完全开源、纯文本 S-Expression 格式，最适合 Git 版本管理与自动化脚本辅助生成/校验，嘉立创可直接下单打样贴片。
     - **立创 EDA 专业版**：内置立创商城封装库与 SMT 贴片一键关联，但工程文件适合通过导出包归档。
  2. **USB 接口形式**：
     - USB Type-C 16-Pin 母座（推荐，主流且耐插拔） vs Micro-USB / USB-A 公头直插。
  3. **主控封装形式**：
     - `FT232HL` (LQFP-48, 0.5mm 间距)：易于手焊/返修，板面积略大。
     - `FT232HQ` (QFN-48, 0.5mm 间距)：体积小巧（适合做超迷你壳体），需热风枪或 SMT 贴片。
  4. **目标端接口布局**：
     - 标配 14-Pin 2.0mm 双排母座（直插 Xilinx 开发板标准 2×7 排针，如原版 HS3）或 14-Pin 2.0mm 牛角座（配合 2mm 灰排线）；
     - 是否同时预留 6-Pin 2.54mm 杜邦排针焊盘（方便飞线调试非标板卡）。
  5. **默认软件生态模式**：
     - **模式 A（推荐默认焊接）**：AMD/Xilinx UG908 `program_ftdi` 官方原生模式（Vivado/Vitis 原生识别，合法无版权风险，且支持 OpenOCD）；
     - **模式 B（0Ω 跳线切换）**：Digilent JTAG-HS3 控制脚映射模式。
- **出口准入标准**：所有选项定型并记录为硬件冻结基线（Tag `v0.1-spec-freeze`）。

---

### Phase 2：原理图设计与多重评审
- **目标**：完成模块化、清晰可读的原理图设计，确保电气逻辑与官方数据手册 100% 吻合。
- **实施步骤**：
  1. **建库与器件核对**：建立/校验 `FT232HL`、`TXU0304`、`93LC56BT-I/OT`、`SN74LVC1G07`、`USBLC6-2SC6`、`USB-C-16P` 等全部符号与封装，核对每一个引脚编号及 LCSC/立创商城现货编号（C 编号）。
  2. **模块化原理图绘制**：
     - Sheet 1 / 模块 A：USB Type-C 输入、ESD 防护、500mA 过流保护与 3.3V LDO 电源树
     - Sheet 2 / 模块 B：FT232HL 核心电路（电源去耦、`VPHY`/`VPLL` 磁珠隔离、12MHz 晶振、`REF` 精密电阻、复位与测试脚）
     - Sheet 3 / 模块 C：`93LC56B` 16-bit EEPROM 电路（含 2.2kΩ/10kΩ 防总线冲突网络）
     - Sheet 4 / 模块 D：双模兼容控制矩阵（0Ω 选焊）、`TXU0304` 1.1V–5.5V 高速电平转换、`SN74LVC1G07` 开漏 `PS_SRST_B` 缓冲、JTAG ESD 保护及 14-Pin/6-Pin 目标接口
     - Sheet 5 / 模块 E：状态指示灯（PWR、VREF 高阻检测灯、ACT 活动灯）
  3. **ERC 自动检查 + 人工 Checklist 审查**：
     - 核对 FT232HL 电源模式（3.3V 外置 LDO 与 `VREGIN`/`VCCD`/`VCORE`/`VCCA` 接法）
     - 核对 USB `D+`/`D-` 极性、CC1/CC2 独立 5.1kΩ 下拉
     - 核对 `93LC56B` 必须是 **16-bit (B后缀)**，`DI`/`DO` 串接 2.2kΩ 防总线争用
     - 核对 `TXU0304` 方向：TCK/TDI/TMS 为 `A → B`（FT232H → 目标），TDO 为 `B → A`（目标 → FT232H）
     - 核对 14-Pin 2.0mm 接口俯视/仰视引脚序（母座镜像防反接核验！）
- **交付物**：原理图工程文件、原理图 PDF、完整 BOM 初稿、评审 Checklist 报告。

---

### Phase 3：4 层 PCB 布局布线与 DFM 审查
- **目标**：在紧凑尺寸内实现优异的 USB 2.0 HS（480 Mbps）与 30 MHz JTAG 信号完整性及良好可制造性。
- **实施步骤**：
  1. **板框与叠层定义**：
     - 推荐尺寸：约 **52 mm × 24 mm**（紧凑 U 盘形态，可适配 3D 打印或铝合金外壳），固定孔/外壳定位槽预留；
     - 推荐叠层：嘉立创标准 4 层板（`JLC04161H-7628` 或 `JLC04161H-3313`，1.6mm 板厚，1oz 外层铜厚）：
       - L1 (Top)：核心器件 + USB 差分线 + JTAG 信号线
       - L2 (Inner1)：**完整 GND 参考平面**（不可被电源/信号线切割！）
       - L3 (Inner2)：3.3V / 5V / VREF 电源分区 + 少量低速控制线
       - L4 (Bottom)：辅助去耦电容、丝印标识、测试点（TP）
  2. **分区布局原则**：
     - 信号流单向直线布局：`USB-C → USBLC6 → FT232HL → TXU0304/LVC1G07 → JTAG ESD → 14-Pin JTAG`；
     - 12MHz 晶振紧贴 FT232HL `OSCI`/`OSCO` 引脚，下方内层铺地屏蔽，禁止其他走线穿越；
     - 去耦电容紧贴各电源引脚（< 2mm），先经电容焊盘再进 IC 引脚。
  3. **高速布线与阻抗控制**：
     - USB `D+`/`D-` 按板厂叠层参数精准计算 **90Ω ±10% 差分阻抗**，等长误差 `< 0.5 mm`，全程参考 L2 完整地平面，尽量不打过孔；
     - JTAG `TCK`/`TMS`/`TDI`/`TDO` 走 50Ω 单端线，源端靠近驱动侧放置 22Ω~33Ω 串联匹配电阻，TCK 两侧包地或保持 ≥3W 间距防串扰；
     - `VREF` 电源走线加粗（≥0.4mm）并就近放置 0.1μF + 1μF 去耦电容（避免过大容性负载冲击目标板热插拔）。
  4. **DRC / DFM 检查与制造输出**：
     - 通过 KiCad DRC（0 Error, 0 Unconnected）；
     - 使用嘉立创 DFM 工具审查焊盘间距、丝印盖焊盘、阻抗线宽、最小孔径（≥0.3mm 过孔 / 0.6mm 焊盘）；
     - 导出 Gerber + Drill（Excellon）+ BOM + 贴片坐标文件（CPL）+ 3D STEP 模型。
- **交付物**：PCB 工程文件、Gerber 压缩包、SMT BOM & CPL 文件、3D 渲染图与 STEP 模型。

---

### Phase 4：打样、贴片焊接与硬件上电测试
- **目标**：验证硬件电源、时钟与 USB 基础通信正常，杜绝短路或反接损坏。
- **测试步骤（严格按序执行）**：
  1. **冷态外观与阻值检测**：
     - 目视/放大镜检查 QFP/TSSOP 引脚连锡、立碑、极性方向（USB-C、FT232HL、TXU0304、LDO、TVS、LED）；
     - 万用表二极管/电阻档测量 `5V-GND`、`3.3V-GND`、`1.8V(VCORE)-GND`、`VREF-GND` 对地阻抗，确认无短路。
  2. **空载上电冒烟测试**：
     - 优先通过限流电源（5V / 150mA 限流）或带过流保护的 USB Hub 上电；
     - 测量静态电流（正常约 40mA ~ 70mA）；
     - 测量关键电压：`VBUS ≈ 5.0V`、`3V3 = 3.30V ± 3%`、`VCORE / VCCA ≈ 1.80V ± 5%`；
     - 确认 PWR 绿灯亮，VREF 灯灭（未接目标板）。
  3. **USB 枚举检测**：
     - 接入 PC，设备管理器/lsusb 应识别到 `FTDI Single RS232-HS`（默认空白 EEPROM 时 VID=`0403`, PID=`6014`）；
     - 示波器抽测 12MHz 晶振波形（如无法枚举时优先排查晶振、USB 差分、`RESET#` 及 `REF` 12kΩ 电阻）。

---

### Phase 5：EEPROM 烧录与 FPGA 实机验证
- **目标**：写入合法且正确的 EEPROM 配置，完成 Vivado / Vitis / OpenOCD 全功能实测。
- **实施步骤**：
  1. **EEPROM 烧录**：
     - **模式 A（推荐，AMD/Xilinx 官方方式）**：在 Vivado Tcl Console 或命令行运行：
       ```tcl
       program_ftdi -write -ftdi FT232H -serial HS3DIY001 -vendor "Xilinx" -board "JTAG-HS3-Custom" -desc "Custom FT232H JTAG Debugger"
       ```
       断电重新插拔 USB 后，检查是否识别为 Xilinx FTDI JTAG 设备。
     - **模式 B（OpenOCD / Digilent 映射测试）**：通过 `FT_PROG` 写入标准 FT232H 配置或使用 OpenOCD `digilent_jtag_hs3.cfg` 直接驱动验证。
  2. **电气电平与环回测试**：
     - 用外部可调电源向 `VREF` 依次输入 **1.2V / 1.8V / 2.5V / 3.3V / 5.0V**，验证 VREF 指示灯状态及 `TCK/TMS/TDI` 输出高电平幅值精准跟随 `VREF`；
     - 断开 `VREF`（0V）时验证目标端引脚呈高阻态（无倒灌电压 < 0.1V）；
     - 触发复位命令验证 Pin 14 (`PS_SRST_B`) 开漏拉低动作正常。
  3. **FPGA / Zynq 实机回归测试**：
     - Vivado Hardware Manager 扫描目标 FPGA/Zynq JTAG 链，读取 IDCODE；
     - 测试不同 TCK 频率：**6 MHz → 15 MHz → 30 MHz** 连续下载 Bitstream 与 ILA 在线抓波形稳定性；
     - 测试 QSPI Flash 烧录（验证大文件长时间传输无丢包、无发热异常）；
     - Zynq-7000 / Zynq UltraScale+ 平台测试 Vitis 软核/ARM 硬核在线 Debug 及 `PS_SRST_B` 硬件复位。

---

### Phase 6：外壳设计与项目归档
- **目标**：提升实用性与可靠性，防止桌面金属短路。
- **交付物**：
  - 基于 PCB 3D STEP 设计的上下卡扣式外壳（支持 3D 打印树脂/尼龙或 CNC 加工）；
  - 最终发布版 Release Tag（`v1.0`），整理完整生产包、烧录工具脚本与故障排查手册。

---

## 3. 主要工程风险与规避措施

| 风险项 | 潜在后果 | 预防与规避措施 |
|---|---|---|
| **EEPROM 型号买错**（如买了 8-bit 的 `93LC56A` 而非 16-bit `93LC56B`） | FT232H 无法读取配置或写入失败 | BOM 强制锁定 `93LC56BT-I/OT`（Microchip 16-bit 组织），原理图显式标注 |
| **EEPROM `DI`/`DO` 直连冲突** | 读写 EEPROM 失败 | 严格按 FTDI 数据手册：`EEDATA` 直连 `DI`，并通过 `2.2kΩ` 电阻接 `DO`，`EEDATA` 侧加 `10kΩ` 上拉至 3.3V |
| **14-Pin 2.0mm 母座引脚镜像反接** | 插上 FPGA 板卡导致 VREF/GND 短路烧板 | 原理图与 PCB 封装双重核验 Top/Bottom 视角，并在 PCB 丝印清楚标注 `Pin1(GND)`、`Pin2(VREF)` 及防呆缺口位置 |
| **电平转换芯片不支持 5V 或低至 1.2V** | 接 5V 老板卡烧芯片，或接 1.2V UltraScale+ 无法识别 | 选用 TI `TXU0304`（1.1V~5.5V 全覆盖 + `Ioff` 断电隔离） |
| **VREF 指示灯直接从 VREF 取电过大** | 目标板弱电流 VREF 被拉低导致通信失败 | 采用超低导通阈值 N-MOSFET（如 `BSS138` / `2N7002`）栅极检测 VREF，LED 电流由本地 3.3V 提供，对 VREF 仅消耗微安级电流 |
| **Vivado 驱动/EEPROM 生态冲突** | 烧录后 Vivado 无法识别或 OE 逻辑反相 | 通过 0Ω 配置电阻兼容 `program_ftdi` 官方模式（推荐默认）与 Digilent HS3 控制模式，杜绝软件锁定风险 |
| **USB 2.0 HS 信号完整性不佳** | 降速为全速（12Mbps）或频繁掉线 | 采用 4 层板确保 L2 完整地平面、严格 90Ω 差分阻抗、选用低结电容 TVS（`USBLC6-2SC6`） |
