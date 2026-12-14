# Xilinx JTAG + UART 二合一调试器全流程开发方案 (v1.0 冻结版)

本文档定义了基于 **FT2232HL + 双路 TXU0304PWR + KiCad 10** 的 Xilinx JTAG+UART 调试器从需求冻结、原理图设计、4 层 PCB 版图、制板手焊、硬件调试、EEPROM 烧录到 FPGA/Zynq 实机验证的完整工程流程。

---

## 1. 已冻结设计基线（Phase 1 确认结果）

| 决策项 | 最终冻结方案 |
| :--- | :--- |
| **EDA 工具** | **KiCad 10**（项目内自带完全独立的 `.kicad_sym` 符号库与 `.pretty` 封装库，开箱即用无缺库） |
| **主控芯片** | **FTDI `FT2232HL` (LQFP-64, 0.5 mm 间距)**，双通道并行：Channel A = 30 MHz JTAG，Channel B = 12 Mbps UART |
| **软件生态模式** | **模式 A：AMD/Xilinx 官方 UG908 `program_ftdi` 原生模式**（合法开源，Vivado/Vitis 原生识别 JTAG+UART，兼容 OpenOCD） |
| **电平转换方案** | **2× TI `TXU0304PWR` (TSSOP-14, 0.65 mm 间距)**，JTAG 与 UART 均支持 **1.1 V ~ 5.5 V** + `Ioff` 断电隔离 |
| **手焊友好策略** | 全板无 QFN / 无 USON / 无 BGA；阻容/LED/磁珠统一 **0603**（若后续希望更小体积可局部改 0402）；ESD 选用带引脚 `USBLC6-2SC6` / `SRV05-4` (SOT-23-6) |
| **目标端 JTAG 接口** | **2×7 2.0 mm 防呆牛角座 (Box Header) + 14-Pin 2.0 mm 灰排线** |
| **目标端 UART 接口** | **4-Pin 2.54 mm 排针**（`VREF_U / TXD / RXD / GND`）+ **3-Pin 2.54 mm 电压选择跳线帽**（`VREF` / `3V3`） |

---

## 2. 全流程里程碑

```mermaid
flowchart LR
    P0["Phase 0\n仓库初始化与论证"] --> P1["Phase 1\n需求冻结 (FT2232HL)"]
    P1 --> P2["Phase 2\nKiCad 10 原理图与核验"]
    P2 --> P3["Phase 3\n4层PCB布局布线"]
    P3 --> P4["Phase 4\nKiCad10复检与打样手焊"]
    P4 --> P5["Phase 5\nprogram_ftdi烧录与实测"]
    P5 --> P6["Phase 6\n外壳设计与量产归档"]
```

---

## 3. 分阶段执行与验收标准

### Phase 2：KiCad 10 原理图设计与多重核验
- **核心核验清单**：
  1. **FT2232HL 全部 64 引脚对照 `DS_FT2232H` 逐一核对**：
     - `VREGIN (Pin 50)` = `+3V3`；`VREGOUT (Pin 49)` = `+1V8` 输出 → 接 `VCORE (Pins 12, 37, 64)` 及 `3.3 μF` + 3× `0.1 μF` 去耦；
     - `VPHY (Pin 4)` 与 `VPLL (Pin 9)` 各自经独立 `600 Ω @ 100 MHz` 磁珠 + `4.7 μF // 0.1 μF` 滤自 `+3V3`；
     - `VCCIO (Pins 20, 31, 42, 56)` 全部接 `+3V3` 且就近配 `0.1 μF`；
     - `REF (Pin 6)` 接 `12.0 kΩ ±1%` 到 GND；`TEST (Pin 13)` 直接接地；`~RESET (Pin 14)` 经 `10 kΩ` 上拉 + `0.1 μF` 对地。
  2. **EEPROM (`93LC56BT-I/OT`, SOT-23-6)**：`Pin 1=DO, 2=VSS, 3=DI, 4=CLK, 5=CS, 6=VCC`；`EEDATA` 直连 `DI` 并经 `2.2 kΩ` 连 `DO`，加 `10 kΩ` 上拉。
  3. **JTAG 电平转换 (`U4: TXU0304PWR`)**：`A1(TCK)/A2(TDI)/A3(TMS) → B1Y/B2Y/B3Y` 经 `33 Ω` 串阻至牛角座，`B4(TDO) → A4Y` 回主控；`ADBUS5 (OE_B)` 经 `SN74LVC1G04DBVR` 反相驱动 `TXU0304 OE`（高有效），另预留 `0 Ω` 焊盘可强制常开调试。
  4. **Zynq 复位 (`U6: SN74LVC1G07DBVR`)**：`ADBUS7 (SRST_B)` 输入 → 开漏输出经 `100 Ω` 接 14-Pin 牛角座 Pin 14。
  5. **UART 电平转换 (`U5: TXU0304PWR`)**：`BDBUS0 (TXD) → A1 → B1Y`（经 `33 Ω`），`B4 (RXD) → A4Y → BDBUS1`；未用输入 `A2/A3` 接地；`VCCB` 经 3-Pin 跳线帽在 `VREF` 与 `+3V3` 间选择。
  6. **自动化检查**：运行脚本检查无孤立网络、无重复位号、无错连引脚，并在 KiCad 10 中执行 ERC（0 Error）。

### Phase 3：4 层 PCB 布局布线与 DFM 审查
- **板框与叠层**：
  - 尺寸：**76 mm × 42 mm**（适合 0603 手焊 + LQFP-64 + 双 TSSOP-14 + 2×7 2.0mm 牛角座 + 4-Pin UART 排针 + 3-Pin 跳线，预留 4× M2.5 安装孔）；
  - 叠层：嘉立创标准 4 层板 `JLC04161H-3313`（1.6 mm，L1 信号/器件、**L2 完整 GND 平面**、L3 电源层 `+3V3/+5V/+1V8/VREF`、L4 辅信号/GND 铺铜与丝印速查表）。
- **关键走线约束**：
  - USB `D+`/`D-`：L1 走 90 Ω 差分对（基于 `JLC04161H-3313` 参数：线宽 `0.15 mm`、间距 `0.15 mm`），穿行 `USBLC6-2SC6`，尽量等长无换层；
  - 12 MHz 晶振紧贴 FT2232HL Pin 2/3，外围 GND 过孔包地；
  - JTAG 信号线走 50 Ω 单端线（线宽 `0.20 mm`），源端 33 Ω 靠近 `TXU0304` 输出端，ESD `SRV05-4` 紧贴 2×7 牛角座摆放。

### Phase 4：KiCad 10 最终复检、打样与手焊
1. 在 KiCad 10 中打开 `hardware/jtag_hs3.kicad_pro`：
   - 原理图按 `F8`（如修改过）并执行 **ERC**；
   - PCB 按 `B` 重新填充铺铜区并执行 **DRC**（确认 0 Error）；
   - 按嘉立创 4 层免费/标准工艺要求导出 Gerber + Excellon 钻孔文件下单。
2. 手焊顺序建议：**FT2232HL (LQFP-64) → USB-C 16P → TXU0304PWR ×2 → SOT-23 器件 (LDO/EEPROM/ESD/逻辑门/MOS) → 12MHz 晶振 → 0603 阻容/磁珠/LED → 牛角座/排针插件**。

### Phase 5：硬件上电、EEPROM 烧录与实机验证
1. **冷态测阻值**：`5V-GND`、`3V3-GND`、`1V8-GND`、`VREF-GND` 均无短路。
2. **空载上电**：限流 5V/150mA 上电，核验 `+3V3 = 3.30V ± 3%`、`+1V8 = 1.80V ± 5%`、`PWR` 绿灯亮，PC 枚举出双通道 FTDI 设备。
3. **烧录 EEPROM**：在 Vivado Tcl Console 或命令行运行：
   ```bash
   program_ftdi -write -ftdi FT2232H -serial HS3U0001 -vendor "Xilinx" -board "JTAG-UART-FT2232H" -desc "Custom FT2232H JTAG+UART Debugger"
   ```
   重新插拔 USB 后，检查：
   - Vivado Hardware Manager 识别出 Xilinx FTDI JTAG 设备；
   - 系统设备管理器出现 1 个独立串口（Channel B），短接串口 `TXD-RXD`（跳线帽置 `3V3`）回环收发正常且 TX/RX LED 闪烁。
4. **FPGA / Zynq 实机验证**：
   - 分别接入 1.8V / 3.3V 目标板，确认 `VREF` 蓝灯亮且电平无误；
   - Vivado 在 **6 MHz → 15 MHz → 30 MHz** 连续下载 Bitstream、ILA 采样及 QSPI 烧录；
   - Zynq 板卡验证 `PS_SRST_B` 硬件复位 + Channel B 串口打印 U-Boot/Linux 控制台日志并行稳定工作。

---

## 4. 关键风险控制表

| 风险项 | 规避措施 |
| :--- | :--- |
| `FT2232HL` 的 `VREGOUT` 忘记接 `VCORE` | 原理图显式命名 `+1V8` 电源网络并连接 Pin 49 → Pin 12/37/64，配 `3.3 μF + 3×0.1 μF` 去耦 |
| 误买 `93LC56A` (8-bit) 导致无法烧录 | BOM 强制锁定 `93LC56BT-I/OT` (16-bit)，SOT-23-6 引脚 `1:DO, 2:VSS, 3:DI, 4:CLK, 5:CS, 6:VCC` 已对照 Microchip 原厂手册核验 |
| 2×7 2.0mm 牛角座引脚顺序与灰排线反接 | 按标准 Xilinx 2×7 编号（奇数脚全 GND，偶数脚 2=VREF, 4=TMS, 6=TCK, 8=TDO, 10=TDI, 12=NC, 14=SRST），PCB 丝印标明 Pin 1 三角与缺口朝向 |
| 1.8V 目标板接 3.3V 串口烧毁 IO | UART 通道配备独立 `TXU0304PWR` + 跳线帽，连低压板卡时将跳线帽插至 `VREF` 侧即可自动同步目标电压 |
| 手焊无引脚封装困难 | 整板淘汰所有 QFN/USON/0402，全部采用外露引脚封装 + 0603 阻容 |
