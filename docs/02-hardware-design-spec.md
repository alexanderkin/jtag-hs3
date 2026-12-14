# Xilinx JTAG-HS3 调试器详细硬件设计规格书

**文档版本**：v0.1 (设计方案评审稿)  
**适用硬件版本**：Rev 1.0  

---

## 1. 设计目标与核心技术指标

本项目旨在设计一款高性能、高可靠、易复刻的 Xilinx/AMD FPGA & Zynq USB-to-JTAG 高速调试器，在电气接口与机械封装上兼容 Digilent JTAG-HS3，并在目标电压范围、接口形态（USB-C）、防护等级与 Vivado 原生合法生态支持方面进行现代化增强。

| 参数项 | 目标规格 | 说明 / 对比原版 JTAG-HS3 |
|---|---|---|
| **主机接口** | USB 2.0 High-Speed (480 Mbps)，USB Type-C 16-Pin 母座 | 升级自 Micro-USB，支持正反插与 C-to-C 线缆 |
| **主控芯片** | FTDI `FT232HL` (LQFP-48)（可选 `FT232HQ` QFN-48） | 硬件 MPSSE 引擎，最高 30 Mbps |
| **配置存储** | Microchip `93LC56BT-I/OT` (2 Kbit, 128×16-bit, SOT-23-6) | 必须使用 B 后缀 16-bit 组织型 |
| **JTAG 最高时钟** | **30 MHz**（支持 100 kHz ~ 30 MHz 连续可调） | 与原版 HS3 一致 |
| **目标参考电压 ($V_{REF}$)** | **1.1 V ~ 5.5 V** | 优于原版（1.8 V ~ 5.0 V），新增支持 1.2 V Versal / UltraScale+ |
| **输出驱动能力** | 最高 12 mA @ 5V / 8 mA @ 3.3V / 4 mA @ 1.8V，三态高阻 | `TI TXU0304` 内置施密特输入与 `Ioff` 断电隔离 |
| **目标板断电防倒灌** | 支持（$V_{REF} = 0\text{ V}$ 时目标端自动高阻，漏电 $< 5\,\mu\text{A}$） | 热插拔安全，不给未上电 FPGA 倒灌电 |
| **Zynq 硬件复位** | 支持 `PS_SRST_B`（Pin 14，开漏输出 + 100 Ω 串阻保护） | 兼容 Zynq-7000 / Zynq UltraScale+ 处理器复位 |
| **目标端连接器** | 标准 Xilinx 14-Pin 2.0 mm 双排连接器 + 预留 6-Pin 2.54 mm 排针 | 兼容所有 Xilinx 官方/第三方开发板 |
| **软件生态兼容** | 双模硬件兼容（0 Ω 选焊）：AMD `program_ftdi`（默认） / Digilent HS3 映射 | 支持 Vivado、Vitis、OpenOCD、openFPGALoader |
| **ESD 防护** | USB 端 IEC 61000-4-2 ±15 kV 空气 / ±8 kV 接触；JTAG 端全线低容 TVS | 保护 PC 主板与昂贵 FPGA 开发板 |
| **建议 PCB 规格** | 4 层板，1.6 mm，沉金/无铅喷锡，尺寸约 52 mm × 24 mm | 嘉立创标准 4 层工艺，90 Ω 差分阻抗受控 |

---

## 2. 系统架构框图

### 2.1 信号与功能架构

```mermaid
flowchart LR
    subgraph Host["主机端 (USB 2.0 HS)"]
        USBC["USB Type-C 16P\n(CC1/CC2 5.1kΩ)"]
        ESD_USB["USBLC6-2SC6\n低容ESD保护"]
        PTC["500mA PPTC\n自恢复保险丝"]
        LDO["3.3V LDO\nTLV75533 / ME6211"]
    end

    subgraph Core["核心控制域 (3.3V)"]
        FT232H["FTDI FT232HL\nUSB 2.0 HS + MPSSE"]
        XTAL["12 MHz ±30ppm\n无源晶振"]
        EEPROM["93LC56BT-I/OT\n128×16-bit EEPROM"]
        CTRL["双模兼容控制矩阵\n(0Ω选焊: UG908 / HS3)"]
        LEDS["状态指示灯\nPWR / VREF / ACT"]
    end

    subgraph Target["目标隔离与电平转换域 (VREF: 1.1V~5.5V)"]
        TXU["TI TXU0304\n4-bit 电平转换\n(3出1入 + 施密特 + Ioff)"]
        SRST["SN74LVC1G07\n开漏复位缓冲 + 100Ω"]
        ESD_JTAG["TPD4E05U06 / ESD5Z\n超低容ESD保护"]
        JTAG14["Xilinx 14-Pin 2.0mm\n(+ 预留 6-Pin 2.54mm)"]
    end

    USBC -->|"D+/D- (90Ω差分)"| ESD_USB --> FT232H
    USBC -->|"VBUS 5V"| PTC --> LDO -->|"+3.3V"| FT232H
    LDO -->|"+3.3V"| TXU
    LDO -->|"+3.3V"| EEPROM
    XTAL <--> FT232H
    EEPROM <-->|"EE_CS/CLK/DATA"| FT232H
    FT232H -->|"TCK/TDI/TMS"| TXU
    TXU -->|"TDO"| FT232H
    FT232H -->|"OE / SRST控制"| CTRL
    CTRL -->|"OE (高有效)"| TXU
    CTRL -->|"SRST_IN"| SRST
    FT232H --> LEDS
    TXU -->|"22Ω~33Ω 源端匹配"| ESD_JTAG --> JTAG14
    SRST -->|"PS_SRST_B (Pin14)"| ESD_JTAG
    JTAG14 -->|"VREF (Pin2)"| TXU
    JTAG14 -->|"VREF检测 (高阻MOS)"| LEDS
```

### 2.2 电源树设计

```mermaid
flowchart TD
    VBUS["USB VBUS (+5.0V)"] --> F1["F1: 500mA 自恢复保险丝 (PPTC)"]
    F1 --> FB0["FB1: 600Ω@100MHz 磁珠"]
    FB0 --> LDO33["U2: 3.3V 低噪声 LDO (TLV75533PDBVR, 500mA)"]
    LDO33 --> RAIL33["+3V3 主电源轨"]
    RAIL33 -->|"直接供电"| VREGIN["FT232HL VREGIN (Pin40) + VCCD (Pin39) + VCCIO"]
    RAIL33 -->|"FB2: 600Ω@100MHz + 4.7uF/0.1uF"| VPHY["FT232HL VPHY (Pin3)"]
    RAIL33 -->|"FB3: 600Ω@100MHz + 4.7uF/0.1uF"| VPLL["FT232HL VPLL (Pin8)"]
    RAIL33 -->|"直接供电"| EE["93LC56BT VCC"]
    RAIL33 -->|"直接供电"| TXU_A["TXU0304 VCCA + LVC1G07/1G04/1G32 VCC"]
    RAIL33 -->|"直接供电"| LED_PWR["PWR / VREF / ACT 指示灯电源"]
    VREGIN -->|"FT232HL 内部 1.8V LDO"| CORE18["VCCA (Pin37) & VCORE (Pin38) = +1.8V\n仅接本地 0.1uF 去耦，严禁外部取电"]
    TARGET_VREF["目标板 Pin2 VREF (1.1V~5.5V)"] -->|"0.1uF + 1uF 去耦"| TXU_B["TXU0304 VCCB"]
    TARGET_VREF -->|"100kΩ 高阻栅极检测"| VREF_MOS["N-MOSFET 驱动 VREF LED"]
```

---

## 3. 核心模块详细电路设计

### 3.1 USB Type-C 与电源模块
1. **USB-C 接口（16-Pin 母座，支持 USB 2.0）**：
   - `CC1`、`CC2` 引脚**必须各自独立**通过 `5.1 kΩ ±1%` 电阻下拉至 GND，确保在任何 USB-C 主机（含 MacBook / 雷电口 / C-to-C 线）下正确协商 5V 供电。
   - `D+`（A6/B6 短接）与 `D-`（A7/B7 短接）就近接入 ESD 器件 `USBLC6-2SC6`，然后以 90 Ω 差分对直接走线至 FT232HL 的 `USBDM`（Pin 6）与 `USBDP`（Pin 7）。
   - 外壳屏蔽脚（SHIELD）通过并联的 `1 MΩ` 电阻 + `4.7 nF / 2 kV` 高压电容（或 0 Ω 可选焊盘）连接至数字 GND，兼顾 ESD 泄放与地环路抑制。
2. **过流与电源滤波**：
   - `VBUS` 串联 `500 mA`（保持电流，1.0 A 熔断）0805 自恢复保险丝 `F1` 及 `600 Ω @ 100 MHz` 磁珠 `FB1`。
   - 外部 3.3V LDO 推荐选用 **`TLV75533PDBVR`**（TI，SOT-23-5，500 mA，低静态电流、高 PSRR、内置软启动与过温保护）或国产高性价比替代 **`ME6211C33M5G-N`** / **`RT9013-33GB`**。
3. **FT232HL 供电模式说明（核验自 `DS_FT232H`）**：
   - 采用 **外置 +3.3V 统一供电模式**（避免 FT232HL 内部 5V→3.3V LDO 发热，同时为外围逻辑和 LED 提供充裕电流）：
     - 将 `VREGIN`（Pin 40）、`VCCD`（Pin 39）以及全部 `VCCIO`（Pin 12, 24, 46）接至外部稳压 `+3V3`；
     - `VPHY`（Pin 3）与 `VPLL`（Pin 8）**必须各自经过独立的 `600 Ω @ 100 MHz` 磁珠 + `4.7 μF // 0.1 μF` 滤波网络**接至 `+3V3`，以保证 480 Mbps USB PHY 眼图质量与 PLL 低抖动；
     - `VCCA`（Pin 37）与 `VCORE`（Pin 38）由芯片内部 1.8V LDO 产生，**各自仅就近放置 `0.1 μF` 去耦电容到 GND**，严禁外部灌电或外接任何负载。
   - *注：在进入 Phase 2 原理图绘制时，将对照官方 `DS_FT232H.pdf` 再次逐引脚核验 LQFP-48 全部 48 个引脚编号。*

---

### 3.2 FT232HL 时钟、复位与参考电路
1. **12 MHz 晶振电路**：
   - 选用 4 脚贴片无源晶振 `12.000 MHz`，频偏 ≤ ±30 ppm（推荐 3225 封装，ESR ≤ 60 Ω，标称负载电容 $C_L = 12\text{ pF}$ 或 $18\text{ pF}$）。
   - 外部匹配电容计算公式：$C_{1} = C_{2} = 2 \times (C_L - C_{\text{stray}})$。若 $C_L = 18\text{ pF}$ 且 PCB 寄生电容 $C_{\text{stray}} \approx 4\text{ pF}$，则选用 `27 pF`（C0G/NP0，0402）。
   - 晶振接地焊盘（Pin 2 & Pin 4）直接打孔接至 L2 完整 GND 平面。
2. **USB 偏置参考电阻 `REF`（Pin 5）**：
   - 必须通过 **`12.0 kΩ ±1%`** 精密贴片电阻接地（0402/0603），不可用 5% 电阻替代，否则可能导致 USB High-Speed 握手机制异常。
3. **复位 `RESET#`（Pin 34）与测试脚 `TEST`（Pin 42）**：
   - `RESET#` 通过 `10 kΩ` 上拉至 `+3V3`，并对地并接 `0.1 μF` 电容形成可靠上电复位延时；
   - `TEST` 引脚**必须直接接地（GND）**，否则芯片无法正常工作。

---

### 3.3 配置 EEPROM 电路（`93LC56BT-I/OT`）
- **器件锁定**：必须采用 Microchip **`93LC56BT-I/OT`**（SOT-23-6 封装，2 Kbit，固定 **128 × 16-bit** 组织结构，支持 2.5V–5.5V 宽压）。
  - *警告*：切勿误用 `93LC56A`（8-bit 组织）或 `93LC46`（容量不足以存放完整 `program_ftdi` 扩展用户区）。
- **经典防冲突接法（严格遵循 FTDI 数据手册）**：
  - `EE_CS`（FT232HL Pin 45）→ `93LC56B` `CS`（Pin 5），加 `10 kΩ` 上拉至 `+3V3`；
  - `EE_CLK`（FT232HL Pin 44）→ `93LC56B` `CLK`（Pin 4），加 `10 kΩ` 上拉至 `+3V3`；
  - `EE_DATA`（FT232HL Pin 43）→ 直接连至 `93LC56B` `DI`（Pin 3），并经过 **`2.2 kΩ`** 串联电阻连至 `93LC56B` `DO`（Pin 1），同时在 `EE_DATA` 节点加 **`10 kΩ`** 上拉电阻至 `+3V3`；
  - `VCC`（Pin 6）接 `+3V3` 并就近放置 `0.1 μF` 去耦电容，`VSS`（Pin 2）接 GND。
  - *(原理图绘制时需再次核对 SOT-23-6 封装的 Pin 1~6 顺序：`1:DO, 2:VSS, 3:DI, 4:CLK, 5:CS, 6:VCC`)*。

---

### 3.4 电平转换与 Zynq 复位电路（含双模兼容控制矩阵）

#### 3.4.1 JTAG 主通道电平转换（`TI TXU0304`）
相比传统方案（如 `SN74AVC4T774` 仅支持到 3.6V，或 `TXB0104` 弱驱动/易振荡），本项目选用 **TI `TXU0304PWR` (TSSOP-14)**：
- **通道方向天然契合 JTAG**：内置 3 路固定 `A → B` 通道 + 1 路固定 `B → A` 通道，无自动方向翻转毛刺，无驱动能力衰减：
  - `A1 → B1`：`FT_TCK` → `JTAG_TCK`（经 22 Ω ~ 33 Ω 源端串联电阻）
  - `A2 → B2`：`FT_TDI` → `JTAG_TDI`（经 22 Ω ~ 33 Ω 源端串联电阻）
  - `A3 → B3`：`FT_TMS` → `JTAG_TMS`（经 22 Ω ~ 33 Ω 源端串联电阻）
  - `B4 → A4`：`JTAG_TDO` → `FT_TDO`（FT232H 侧串 22 Ω 保护电阻）
- **宽电压供电**：`VCCA` 接本地 `+3V3`，`VCCB` 接目标板 `VREF`（**1.1 V ~ 5.5 V**）。
- **断电隔离与热插拔安全**：任一侧供电掉电（$< 0.1\text{ V}$）时，所有 I/O 自动进入 `Ioff` 高阻隔离态，彻底消除目标板未上电时的寄生倒灌问题。
- **施密特触发输入**：有效抑制长排线引入的边沿振铃与噪声。

#### 3.4.2 Zynq `PS_SRST_B` 开漏复位电路
- 采用 **TI `SN74LVC1G07DBVR`**（SOT-23-5，单路非反相开漏缓冲器，输入 5.5V 耐压，输出开漏 5.5V 耐压，带 `Ioff` 断电隔离）。
- 输出端串联 **`100 Ω`** 限流保护电阻后接至 14-Pin 接口 **Pin 14 (`PS_SRST_B`)**，与 Digilent JTAG-HS3 原厂保护规范一致，防止目标端误短接至电源烧毁缓冲器。
- 当输入为高电平时，输出呈高阻（释放目标板复位，由目标板自身上拉至其 PS I/O 电压）；当输入拉低时，强力拉低目标板 `PS_SRST_B` 执行硬件复位。

#### 3.4.3 双模兼容控制矩阵（0 Ω 选焊实现一板双生态）

通过调研 Vivado 官方 `program_ftdi`（UG908）规范与 OpenOCD 官方 `digilent_jtag_hs3.cfg`（`ftdi_layout_init 0x2088 0x308b`、`nSRST -data 0x2000 -noe 0x1000`），两者的主 JTAG 数据脚（`ADBUS0~3`）完全一致，仅 `OE` 与 `SRST` 控制脚存在差异。本设计用两颗极低成本的小逻辑门（`SN74LVC1G04` 反相器 + `SN74LVC1G32` 或门，单价均约 ¥0.12）配合 0 Ω 配置电阻，在同一块 PCB 上实现 **100% 硬件双模兼容**：

| 控制信号 | 模式 A（默认推荐）：AMD/Xilinx `program_ftdi` (UG908) | 模式 B（选焊）：Digilent JTAG-HS3 兼容映射 | 硬件实现方式 |
|---|---|---|---|
| **JTAG 数据脚** | `ADBUS0=TCK`, `ADBUS1=TDI`, `ADBUS2=TDO`, `ADBUS3=TMS` | 完全相同 | 直连 `TXU0304` A 侧 |
| **VCCO 检测脚** | `ADBUS4` = `VCCO_JTAG_ON`（内部弱上拉或高电平有效） | 未使用 | 经 10 kΩ 上拉至 `+3V3`（或可选接 VREF 比较信号） |
| **`TXU0304 OE`**（高有效，100kΩ 下拉默认高阻） | `ADBUS5` (`OE_B`, 低有效) → `SN74LVC1G04` 反相 → **`R_MODE_A1 (0Ω 焊接)`** → `TXU_OE` | `ADBUS7` (`0x0080`, 高有效) → **`R_MODE_B1 (0Ω DNP)`** → `TXU_OE` | 二选一焊接；另预留 `R_OE_FORCE (0Ω DNP)` 到 `+3V3` 方便极端调试时强制使能 |
| **`SN74LVC1G07` 输入**（低拉复位，高释放） | `ADBUS7` (`SRST_B`, 低有效) → **`R_MODE_A2 (0Ω 焊接)`** → `SRST_IN` | `OR(ACBUS4, ACBUS5)` via `SN74LVC1G32` → **`R_MODE_B2 (0Ω DNP)`** → `SRST_IN` | `SRST_IN` 默认 10 kΩ 上拉至 `+3V3`，上电及未初始化时保证不误复位目标板 |

**模式 B 逻辑真值验证（`Y = ACBUS4 OR ACBUS5` 驱动 `SN74LVC1G07`）**：
- `ACBUS4 = 1`（`/OE` 禁能或芯片复位高阻上拉）→ `Y = 1` → `PS_SRST_B` 高阻释放；
- `ACBUS4 = 0, ACBUS5 = 1`（`/OE` 使能，释放复位）→ `Y = 1` → `PS_SRST_B` 高阻释放；
- `ACBUS4 = 0, ACBUS5 = 0`（`/OE` 使能，触发复位）→ `Y = 0` → `PS_SRST_B` 开漏拉低！

---

### 3.5 FT232HL 引脚分配汇总表

| FT232HL 引脚组 | 信号名 | 方向 | 功能说明 |
|---|---|---|---|
| `ADBUS0` | `FT_TCK` | Output | JTAG 时钟输出 → `TXU0304 A1` |
| `ADBUS1` | `FT_TDI` | Output | JTAG 数据输出 → `TXU0304 A2` |
| `ADBUS2` | `FT_TDO` | Input | JTAG 数据输入 ← `TXU0304 A4` |
| `ADBUS3` | `FT_TMS` | Output | JTAG 状态机控制 → `TXU0304 A3` |
| `ADBUS4` | `VCCO_JTAG_ON` | Input / GPIO | 模式 A 检测脚（预留 10kΩ 上拉 / VREF 有效检测） |
| `ADBUS5` | `UG908_OE_B` | Output | 模式 A JTAG 缓冲使能（低有效，经反相器控制 `TXU_OE`） |
| `ADBUS6` | `UG908_POR_B` | Output | 模式 A 预留 `PS_POR_B` 测试点（TP） |
| `ADBUS7` | `UG908_SRST_B / HS3_OE` | Output | 模式 A 为 `SRST_B`；模式 B 为 `TXU_OE`（0Ω 切换） |
| `ACBUS4` | `HS3_SRST_NOE` | Output | 模式 B `SRST` 负使能（`-noe 0x1000`，默认 10kΩ 上拉） |
| `ACBUS5` | `HS3_SRST_DATA` | Output | 模式 B `SRST` 数据脚（`-data 0x2000`，默认 10kΩ 上拉） |
| `ACBUS8` / `ACBUS9` | `LED_ACT#` | Output | 预留活动状态 LED 驱动（或由 `PWREN#` / TXRX LED 配置驱动） |
| `EE_CS / CLK / DATA` | Microwire | I/O | 连接 `93LC56BT-I/OT` 配置 EEPROM |
| `USBDM / USBDP` | USB 2.0 HS | Diff I/O | 90 Ω 差分对连接 `USBLC6-2SC6` 与 USB-C |

---

### 3.6 目标端 14-Pin 2.0mm Xilinx 标准接口定义

严格遵循 Xilinx Platform Cable / Digilent JTAG-HS3 14-Pin（2×7，2.0 mm 间距）标准引脚定义：

| 奇数引脚 | 信号名 | 方向 | 偶数引脚 | 信号名 | 方向 | 说明 |
| :---: | :--- | :---: | :---: | :--- | :---: | :--- |
| **Pin 1** | `GND` | — | **Pin 2** | `VREF` | Input | 目标参考电源（1.1V ~ 5.5V），为 `TXU0304 VCCB` 供电 |
| **Pin 3** | `GND` | — | **Pin 4** | `TMS` | Output | JTAG Test Mode Select（串 22~33 Ω） |
| **Pin 5** | `GND` | — | **Pin 6** | `TCK` | Output | JTAG Test Clock（串 22~33 Ω） |
| **Pin 7** | `GND` | — | **Pin 8** | `TDO` | Input | JTAG Test Data Out（来自目标板） |
| **Pin 9** | `GND` | — | **Pin 10** | `TDI` | Output | JTAG Test Data In（串 22~33 Ω） |
| **Pin 11** | `GND` | — | **Pin 12** | `GND / NC` | — | 标准为 NC 或 GND（建议加 0 Ω 焊盘可选接地，默认 NC 兼容所有板卡） |
| **Pin 13** | `GND` | — | **Pin 14** | `PS_SRST_B` | Open-Drain | Zynq 系统复位（`SN74LVC1G07` + 100 Ω 串阻） |

> **关键防呆设计**：
> 1. 所有奇数脚（1/3/5/7/9/11/13）全部接地，为相邻偶数脚上的高速 JTAG 信号提供紧耦合回流路径，显著降低排线串扰与 EMI；
> 2. 预留 1 组 **6-Pin 2.54 mm 排针焊盘**（`VREF`, `GND`, `TCK`, `TMS`, `TDI`, `TDO`）与 `SRST` 测试焊盘，便于使用普通杜邦线临时连接非标实验板；
> 3. JTAG 全部 5 条信号线（`TCK`, `TMS`, `TDI`, `TDO`, `PS_SRST_B`）及 `VREF` 均加装超低结电容（$< 0.5\text{ pF}$）TVS 阵列（如 TI `TPD4E05U06` + `ESD5Z5.0T1G`），确保 30 MHz 边沿陡峭无失真。

---

### 3.7 状态指示灯设计
1. **PWR（绿色 0603 LED）**：接本地 `+3V3`（串 1 kΩ 限流电阻），USB 供电正常即常亮。
2. **VREF（蓝色/黄色 0603 LED）**：**严禁直接并联在目标板 VREF 上**（否则在 1.2V/1.8V 低压下无法点亮且会给弱驱动目标板带来毫安级负载）。采用超低阈值 N-MOSFET（如 `DMN2075U` 或 `BSS138`，$V_{GS(th)} < 1.0\text{ V}$）：
   - `VREF` → `10 kΩ` 限流电阻 → MOSFET Gate（Gate 对地接 `1 MΩ` 泄放电阻）；
   - LED 阳极接本地 `+3V3`（串 1 kΩ 电阻），阴极经 MOSFET Drain/Source 接地；
   - 目标板接入 `VREF ≥ 1.1 V` 时自动点亮，对目标板 `VREF` 仅吸取 $< 2\,\mu\text{A}$ 电流！
3. **ACT / READY（橙色 0603 LED）**：由 FT232HL `ACBUS`（可配置为 `PWREN#` 或 `TX/RX LED`）经限流电阻低有效驱动，指示 USB 枚举就绪或数据活动状态。

---

## 4. PCB 叠层与高速设计规范

### 4.1 推荐 4 层板叠层（嘉立创免费/标准 4 层 `JLC04161H-7628` 或 `JLC04161H-3313`）

| 叠层 | 名称 | 用途与设计约束 |
| :---: | :--- | :--- |
| **L1** | Top Layer (信号+器件) | 全部主器件单面贴片（降低 SMT 成本），走 USB 90 Ω 差分对与 JTAG 主信号 |
| **L2** | Inner 1 (**完整 GND 平面**) | **100% 完整参考地平面**，严禁跨分割走线，紧邻 L1（介质厚约 0.1~0.2 mm）实现低回流电感 |
| **L3** | Inner 2 (Power / 辅助) | `+5V`、`+3V3`、`VREF` 铜皮分区铺设及少量低速控制线（EEPROM、LED） |
| **L4** | Bottom Layer (铺地+测试点) | 完整铺地缝合过孔 + 关键电压/信号测试点（`5V`, `3V3`, `1V8`, `VREF`, `GND`, `TCK/TMS/TDI/TDO/SRST`）+ 清晰丝印引脚定义表 |

### 4.2 关键布局布线规则
1. **USB 2.0 High-Speed 90 Ω 差分对**：
   - 按所选板厂叠层使用阻抗计算器精确设置线宽/线距（例如 `JLC04161H-3313` 介质 0.0994 mm 时，90 Ω 差分约 `0.15 mm 线宽 / 0.15 mm 间距`；最终按打样所选叠层复核）；
   - `D+`/`D-` 严格等长（长度差 `< 0.5 mm`），全程走在 L1 参考 L2 完整地平面，不换层、不绕锐角、两侧距其他铜皮保留 $\ge 3\text{W}$ 净空；
   - `USBLC6-2SC6` 紧贴 USB-C 接口摆放，采用直通穿行式布线（Flow-through），避免 T 型分支 Stub。
2. **12 MHz 晶振区**：
   - 晶振与两颗负载电容距离 FT232HL `OSCI`/`OSCO` `< 5 mm`；
   - 晶振区域外围打 GND 包地过孔，下方 L2 保留完整地屏蔽层，严禁任何其他信号线从晶振下方穿过。
3. **JTAG 30 MHz 信号完整性**：
   - `22 Ω ~ 33 Ω` 源端串联阻尼电阻紧靠 `TXU0304` 输出脚（B1/B2/B3）放置；
   - `TCK` 与 `TMS`/`TDI`/`TDO` 保持 $\ge 3\text{W}$ 线距，长度差尽量控制在 `< 5 mm` 以内；
   - `VREF` 滤波电容（`0.1 μF + 1 μF`）紧贴 `TXU0304 VCCB` 引脚，避免大容量电容（禁止用 10 μF 以上）防止热插拔瞬间拉垮目标板电源。
4. **结构与丝印**：
   - 外形尺寸建议 `52 mm × 24 mm`（四角 R2.0 mm 圆角），预留 2 个 M2 定位孔（或外壳卡槽）；
   - 背面丝印直接印刷 **14-Pin 引脚速查表** 与 **工作模式（UG908 / HS3）跳线说明**，极大方便现场调试。

---

## 5. 预估关键 BOM 与成本核算（单套参考，未含制板费）

| 类别 | 推荐型号 | 封装 | 数量 | 参考单价 (RMB) | 备注 / 替代 |
| :--- | :--- | :--- | :---: | :---: | :--- |
| USB-to-MPSSE 主控 | `FT232HL` | LQFP-48 | 1 | ¥22.0 ~ ¥28.0 | 可换 `FT232HQ` (QFN-48) |
| 配置 EEPROM | `93LC56BT-I/OT` | SOT-23-6 | 1 | ¥2.5 | **必须为 16-bit B 型** |
| 宽压电平转换 | `TXU0304PWR` | TSSOP-14 | 1 | ¥4.5 ~ ¥6.0 | 1.1V–5.5V, 3出1入 |
| 开漏复位缓冲 | `SN74LVC1G07DBVR` | SOT-23-5 | 1 | ¥0.4 | 5.5V 耐压开漏 |
| 模式兼容小逻辑 | `SN74LVC1G04DBVR` + `SN74LVC1G32DBVR` | SOT-23-5 | 各 1 | ¥0.3 | 兼容双生态模式 |
| 3.3V LDO | `TLV75533PDBVR` (或 `ME6211C33M5G-N`) | SOT-23-5 | 1 | ¥1.5 (或 ¥0.3) | 500mA 低噪声 |
| USB ESD 保护 | `USBLC6-2SC6` | SOT-23-6 | 1 | ¥0.6 | <3 pF，USB 2.0 HS 专用 |
| JTAG ESD 保护 | `TPD4E05U06DQA` + `ESD5Z5.0T1G` | USON-10 + SOD-523 | 1+2 | ¥1.5 | <0.5 pF 超低结电容 |
| 12 MHz 晶振 | `12.000MHz ±20ppm 18pF` | SMD-3225-4P | 1 | ¥0.6 | 无源贴片晶振 |
| VREF 检测 MOS | `DMN2075U-7` (或 `BSS138`) | SOT-23 | 1 | ¥0.3 | 低阈值高阻检测 |
| 接口连接器 | USB-C 16P 母座 + 2×7 2.0mm 母座/牛角座 | SMD / THT | 各 1 | ¥2.5 | 可另配 2mm 14P 灰排线 |
| 被动器件 & LED | 阻容、磁珠、500mA PPTC、3 颗 0603 LED | 0402/0603/0805 | 若干 | ¥2.5 | 含 12kΩ 1% 精密电阻 |
| **合计元器件成本** | — | — | — | **约 ¥39 ~ ¥48** | 4 层板嘉立创打样低至免费/¥20 |

---

## 6. 软件配置与合规说明

### 6.1 推荐路径（模式 A）：AMD/Xilinx 官方 `program_ftdi`
- **优势**：100% 合法合规（无需盗用或破解 Digilent 加密校验扇区），Vivado 2020.2 及以上版本（含 Vitis / Hardware Server）原生免驱识别，性能与稳定性等同官方下载器，同时完全兼容 OpenOCD / `openFPGALoader`。
- **一键烧录命令**（在 Vivado 安装目录命令行或 Tcl Console 中运行）：
  ```bash
  program_ftdi -write -ftdi FT232H -serial HS3DIY001 -vendor "Xilinx" -board "JTAG-HS3-Custom" -desc "Custom FT232H JTAG Debugger"
  ```
- **验证命令**：
  ```bash
  program_ftdi -read
  ```

### 6.2 备选路径（模式 B）：OpenOCD / Digilent 兼容映射
- 焊接 `R_MODE_B1` / `R_MODE_B2`（断开 `R_MODE_A1` / `R_MODE_A2`）后，硬件控制引脚完全对齐 OpenOCD 官方 `interface/ftdi/digilent_jtag_hs3.cfg`：
  ```tcl
  adapter driver ftdi
  ftdi vid_pid 0x0403 0x6014
  ftdi layout_init 0x2088 0x308b
  ftdi layout_signal nSRST -data 0x2000 -noe 0x1000
  ```
- 特别适合嵌入式 Linux、RISC-V 软核、无 Vivado 环境的开源 FPGA 工具链（OpenOCD / openFPGALoader / UrJTAG）。

---

## 7. 进入原理图绘制前的最终确认清单

在正式启动 Phase 2 原理图绘制之前，请确认以下 5 项偏好：
1. **EDA 软件**：使用 **KiCad 8/9**（推荐，便于本仓库 Git 托管与脚本化生成/校验）还是 **立创 EDA 专业版**？
2. **主控封装**：选 **`FT232HL` (LQFP-48)**（易焊接）还是 **`FT232HQ` (QFN-48)**（极小体积）？
3. **14-Pin 目标端接法**：选 **2.0mm 2×7 贴片/插件母座**（直接插在板卡 2mm 排针上，像原版 HS3）还是 **2.0mm 2×7 牛角座 + 灰排线**？是否同时保留 6-Pin 2.54mm 排针焊盘？
4. **阻容最小封装**：选 **0402**（紧凑，适合 SMT 贴片）还是 **0603**（方便纯手工焊接）？
5. **默认工作模式**：默认按 **模式 A（AMD `program_ftdi` 原生模式）** 标注焊接，同时保留模式 B 选焊焊盘，是否符合你的使用场景（Vivado / Vitis / OpenOCD）？
