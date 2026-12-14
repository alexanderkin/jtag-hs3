# Xilinx JTAG + UART 高速二合一调试器 (FT2232HL / KiCad 10)

基于 **FTDI FT2232HL (LQFP-64)** + **双路 TI TXU0304PWR 宽电压电平转换器** + **93LC56BT-I/OT 配置 EEPROM** 设计的 Xilinx/AMD FPGA & Zynq 高速 **USB-to-JTAG + UART 二合一调试器**。采用 **KiCad 10** 设计，**整板 100% 手焊友好封装**（无 QFN / 无 BGA / 无 USON，阻容统一 0603）。

## 核心特性

- **一根 USB-C 线同时支持 JTAG + 串口**：
  - **Channel A (`ADBUS`)**：30 MHz 硬件 MPSSE JTAG，支持 AMD/Xilinx Vivado、Vitis、OpenOCD、`openFPGALoader`；
  - **Channel B (`BDBUS`)**：独立高速 USB 转 UART 串口（最高 12 Mbps），PC 端自动识别为独立 COM 口 / `/dev/ttyUSBx`，边下 Bitstream 边看 Zynq / MicroBlaze 串口输出。
- **AMD/Xilinx 官方 `program_ftdi` 原生生态 (UG908)**：直接通过 Vivado 内置 `program_ftdi -write -ftdi FT2232H ...` 命令一键烧录 EEPROM，100% 合法合规、无需第三方破解固件，Vivado/Vitis 原生免驱识别。
- **JTAG & UART 双通道超宽压电平转换 (1.1 V ~ 5.5 V)**：
  - 采用两颗 **TI `TXU0304PWR` (TSSOP-14, 0.65mm 间距)** 分别负责 JTAG 与 UART 电平转换，全面覆盖 Versal/UltraScale+ (1.2V/1.8V)、7 系列/Zynq-7000 (1.8V/2.5V/3.3V) 及 5V 逻辑；
  - 内置施密特触发输入与 `Ioff` 断电隔离，目标板掉电时自动高阻防倒灌；
  - UART 端配 **3-Pin 2.54 mm 跳线帽**，可在「跟随目标板 `VREF`」与「固定本地 `3V3`（独立当普通 USB-TTL 用）」间自由切换。
- **完整 Zynq 复位支持 (`PS_SRST_B`)**：独立 `SN74LVC1G07DBVR` 开漏输出缓冲 + `100 Ω` 限流保护电阻接至 14-Pin 接口 Pin 14。
- **100% 手焊友好封装**：主控 LQFP-64、电平转换 TSSOP-14、逻辑/LDO/ESD 全为 SOT-23-5/SOT-23-6、阻容 LED 统一 0603；JTAG 采用 **2×7 2.0 mm 防呆牛角座 + 灰排线**。

## 仓库目录结构

```text
jtag-hs3/
├── docs/                           # 设计与开发文档
│   ├── 01-project-roadmap.md       # 全流程开发方案与里程碑计划
│   └── 02-hardware-design-spec.md  # 详细硬件设计规格书 (v1.0 冻结版)
├── hardware/
│   ├── jtag_hs3.kicad_pro          # KiCad 10 工程文件
│   ├── jtag_hs3.kicad_sch          # 完整原理图 (含自包含符号定义)
│   ├── jtag_hs3.kicad_pcb          # 2 层紧凑型 PCB 版图 (60mm × 30mm，全 45° 走线)
│   ├── sym-lib-table               # 本地符号库映射表
│   ├── fp-lib-table                # 本地封装库映射表
│   └── libraries/                  # 自包含 KiCad 符号库与封装库
│       ├── jtag_hs3.kicad_sym
│       └── jtag_hs3.pretty/
├── scripts/                        # 工程生成与电气/网表自动化核验脚本
├── manufacturing/                  # 生产制造输出（BOM、贴片/焊接指南、后续 Gerber）
├── firmware/                       # EEPROM 烧录脚本 (program_ftdi / OpenOCD 配置)
└── mechanical/                     # 3D 外壳模型预留目录
```

## 文档导航

1. [全流程开发方案 (docs/01-project-roadmap.md)](docs/01-project-roadmap.md)
2. [详细硬件设计规格书 (docs/02-hardware-design-spec.md)](docs/02-hardware-design-spec.md)
3. [EEPROM 烧录与调试指南 (firmware/README.md)](firmware/README.md)

## 当前进度

- [x] Phase 0：Git 项目初始化与架构方案论证
- [x] Phase 1：需求冻结（`FT2232HL` JTAG+UART 双通道、KiCad 10、全手焊 0603 封装、2×7 2.0mm 牛角座、AMD UG908 模式）
- [x] Phase 2：KiCad 10 完整原理图、自包含器件库与自动化电气/引脚核验
- [x] Phase 3：2 层紧凑型 PCB (`60 mm × 30 mm`) 双面布局、全 45° 八方向布线、零飞线连通性及视觉复核
- [ ] Phase 4：在 KiCad 10 中按 `B` 填充正反 GND 铜皮、复检 ERC/DRC、导出 Gerber 2 层制板与手焊贴片
- [ ] Phase 5：上电冒烟测试、`program_ftdi` 烧录与 Vivado / Zynq 实机验证
