# Xilinx JTAG-HS3 兼容高速调试器

基于 **FTDI FT232HL** + **TI TXU0304 宽电压电平转换器** + **93LC56B 配置 EEPROM** 设计的 Xilinx/AMD FPGA & Zynq 高速 USB-to-JTAG 调试器，兼容标准 Xilinx 14-Pin 2.0mm JTAG 接口（含 Zynq `PS_SRST_B` 开漏复位），支持 **1.1V ~ 5.5V** 宽范围目标板参考电压（超越原版 JTAG-HS3 的 1.8V ~ 5.0V），最高 JTAG 时钟频率可达 **30 MHz**。

## 核心特性

- **高速 USB 2.0 (480 Mbps) 接口**：采用 USB Type-C 接口（支持正反插与 C-to-C 线缆），配合 FT232HL 硬件 MPSSE 引擎，支持最高 30 MHz JTAG TCK。
- **超宽目标电压范围 (1.1V ~ 5.5V)**：采用 TI `TXU0304` 固定方向双电源电平转换芯片，全面覆盖 Xilinx Versal / UltraScale+ (1.2V/1.8V)、7 系列 / Zynq-7000 (1.8V/2.5V/3.3V) 及传统 5V CPLD；内置 `Ioff` 断电隔离与施密特触发输入，支持热插拔与目标板断电防倒灌。
- **完整 Zynq 复位支持 (`PS_SRST_B`)**：独立 `SN74LVC1G07` 开漏输出缓冲器 + 100Ω 限流保护电阻，连接至 14-Pin 接口 Pin 14，支持 Vitis / Vivado / OpenOCD 复位 Zynq 处理器核。
- **双模式硬件兼容（0Ω 选焊）**：通过零成本 0Ω 配置电阻同时兼容：
  - **模式 A（推荐，合法开源原生支持）**：AMD/Xilinx UG908 `program_ftdi` 官方映射，可直接使用 Vivado 内置 `program_ftdi` 命令烧录 EEPROM 并被 Vivado/Vitis 原生识别；
  - **模式 B（Digilent JTAG-HS3 兼容映射）**：严格匹配 `digilent_jtag_hs3.cfg`（`ADBUS7` + `ACBUS4/5`）控制逻辑，便于 OpenOCD 等工具开箱即用。
- **工业级防护与信号完整性**：USB 端与 JTAG 端全线低电容 TVS ESD 保护、500mA 自恢复保险丝、4 层板 90Ω 差分阻抗控制与 JTAG 源端串联端接。

## 仓库目录结构

```text
jtag-hs3/
├── docs/                           # 设计与开发文档
│   ├── 01-project-roadmap.md       # 全流程开发方案与里程碑计划
│   └── 02-hardware-design-spec.md  # 详细硬件设计规格书（原理图与 PCB 规范）
├── hardware/
│   ├── libraries/                  # 自定义原理图符号、PCB 封装与 3D 模型
│   ├── schematic/                  # 原理图工程文件与导出 PDF
│   └── pcb/                        # PCB 版图文件与阻抗/叠层配置
├── manufacturing/                  # 生产制造输出（Gerber、钻孔、BOM、CPL 贴片坐标）
├── firmware/                       # EEPROM 烧录脚本（program_ftdi / FT_PROG / OpenOCD 配置）
├── mechanical/                     # 3D 外壳模型（STEP/STL）与结构图
├── .gitignore
└── README.md
```

## 文档导航

1. [全流程开发方案 (docs/01-project-roadmap.md)](docs/01-project-roadmap.md)
2. [详细硬件设计规格书 (docs/02-hardware-design-spec.md)](docs/02-hardware-design-spec.md)

## 当前进度

- [x] Phase 0：Git 项目初始化、全流程开发方案与详细硬件设计规格书
- [ ] Phase 1：需求细节确认（EDA 工具选型、封装与接口确认、EEPROM 生态模式确认）
- [ ] Phase 2：原理图设计与 ERC / 人工走查评审
- [ ] Phase 3：4 层 PCB 布局布线、阻抗核验与 DRC / DFM 审查
- [ ] Phase 4：制板打样、焊接贴片与硬件基础测试
- [ ] Phase 5：EEPROM 烧录与 Vivado / OpenOCD 实机回归验证
