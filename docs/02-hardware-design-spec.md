# Xilinx JTAG + UART 二合一调试器详细硬件设计规格书 (v1.0 冻结版)

**文档版本**：v1.0 (方案冻结，与 KiCad 10 原理图及 PCB 一一对应)  
**EDA 工具**：KiCad 10  
**硬件版本**：Rev 1.0  

---

## 1. 核心技术规格

| 参数项 | 冻结规格 | 说明 |
| :--- | :--- | :--- |
| **主机接口** | USB 2.0 High-Speed (480 Mbps)，USB Type-C 16-Pin 母座 | 独立双 5.1 kΩ CC 下拉，兼容 C-to-C 线 |
| **USB 桥接主控** | FTDI **`FT2232HL`** (LQFP-64, 0.5 mm 间距) | 易手焊；Channel A = JTAG，Channel B = UART |
| **配置 EEPROM** | Microchip **`93LC56BT-I/OT`** (SOT-23-6, 128×16-bit) | 经 AMD 官方 `program_ftdi` 写入配置 |
| **JTAG 性能** | 最高 **30 MHz**，支持 `TCK / TDI / TDO / TMS / PS_SRST_B` | 对齐 AMD UG908 (`ADBUS5=OE_B`, `ADBUS7=SRST_B`) |
| **UART 性能** | 最高 **12 Mbps**，独立 `TXD / RXD`（支持 1.1V~5.5V 或本地 3.3V） | 3-Pin 跳线选择跟随目标 `VREF` 或固定 `+3V3` |
| **电平转换芯片** | **2× TI `TXU0304PWR`** (TSSOP-14, 0.65 mm 间距) | 1.1 V ~ 5.5 V，施密特输入，`Ioff` 断电隔离 |
| **Zynq 复位缓冲** | TI **`SN74LVC1G07DBVR`** (SOT-23-5) + `100 Ω` 串阻 | 5.5 V 耐压真开漏输出，接 14-Pin Pin 14 |
| **目标端 JTAG 接口** | **2×7 2.0 mm 防呆牛角座 (Box Header)** + 14-Pin 灰排线 | 奇数脚全 GND，偶数脚依次 VREF/TMS/TCK/TDO/TDI/NC/SRST |
| **目标端 UART 接口** | **4-Pin 2.54 mm 排针** (`VREF_U / TXD / RXD / GND`) | 配 3-Pin 2.54 mm 电压选择跳线帽 |
| **ESD 与过流防护** | `500 mA` PPTC + `USBLC6-2SC6` (USB) + 2× `SRV05-4` (JTAG/UART) | 全带引脚 SOT-23-6 封装，易手焊 |
| **阻容最小封装** | 统一 **0603** | 手焊友好；待评审尺寸后如需迷你化可局部缩 0402 |
| **PCB 规格** | **2 层紧凑板** (`60 mm × 30 mm`, 推荐 `1.0 mm` FR4 / 兼容 `1.6 mm`) | 双面布局（顶层 IC/接口，底层 0603 阻容），全 45° 走线，正反 GND 铺铜 |

---

## 2. 系统架构与电源树

### 2.1 功能框图

```mermaid
flowchart LR
    subgraph Host["USB 2.0 HS 电源与主机端"]
        USBC["J1: USB-C 16P\n(CC1/CC2 5.1kΩ)"]
        ESD1["D6: USBLC6-2SC6"]
        PTC["F1: 500mA PPTC"]
        LDO["U2: TLV75533PDBVR\n5V -> 3.3V (500mA)"]
    end

    subgraph Core["FT2232HL 双通道核心域 (+3V3 / +1V8)"]
        FT["U1: FT2232HL (LQFP-64)\nCh.A: MPSSE JTAG\nCh.B: UART"]
        XTAL["Y1: 12MHz ±20ppm\n(3225 4P)"]
        EE["U3: 93LC56BT-I/OT\n16-bit EEPROM"]
        INV["U7: SN74LVC1G04\nOE_B 反相器"]
        LEDS["D1~D5 LED\nPWR/READY/VREF/TX/RX"]
    end

    subgraph JTAG_IO["JTAG 隔离域 (VREF: 1.1V~5.5V)"]
        TXU1["U4: TXU0304PWR\nTCK/TDI/TMS (A->B)\nTDO (B->A)"]
        SRST["U6: SN74LVC1G07\n开漏 + 100Ω"]
        ESD2["D7: SRV05-4\nJTAG ESD"]
        JTAG14["J2: 2x7 2.0mm\n防呆牛角座"]
    end

    subgraph UART_IO["UART 隔离域 (VREF_U: VREF 或 3V3)"]
        JMP["J4: 3-Pin 跳线\nVREF / +3V3"]
        TXU2["U5: TXU0304PWR\nTXD (A->B)\nRXD (B->A)"]
        ESD3["D8: SRV05-4\nUART & SRST ESD"]
        UART4["J3: 4-Pin 2.54mm\nUART 排针"]
    end

    USBC -->|"D+/D- (90Ω)"| ESD1 --> FT
    USBC -->|"VBUS 5V"| PTC --> LDO -->|"+3V3"| FT
    XTAL <--> FT
    EE <-->|"EECS/CLK/DATA"| FT
    FT -->|"ADBUS0~3"| TXU1
    FT -->|"ADBUS5 (OE_B)"| INV -->|"OE (高有效)"| TXU1
    FT -->|"ADBUS7 (SRST_B)"| SRST
    TXU1 -->|"33Ω 串阻"| ESD2 --> JTAG14
    SRST -->|"100Ω"| ESD3 --> JTAG14
    JTAG14 -->|"Pin2 VREF"| TXU1
    JTAG14 -->|"VREF"| JMP
    LDO -->|"+3V3"| JMP -->|"VREF_U"| TXU2
    FT -->|"BDBUS0/1 (TXD/RXD)"| TXU2 -->|"33Ω"| ESD3 --> UART4
    FT --> LEDS
```

### 2.2 电源树与去耦规范

1. **`+5V_USB`**：USB-C `VBUS` → `F1`（500 mA 0805 自恢复保险丝）→ `FB1`（600 Ω @ 100 MHz 0603 磁珠）→ `U2: TLV75533PDBVR`（`IN` 配 `10 μF + 0.1 μF`，`EN` 接 `IN`）。
2. **`+3V3` 主电源轨**：`U2` `OUT` 配 `10 μF + 0.1 μF` 滤波后，分路供给：
   - `FT2232HL` `VREGIN`（Pin 50）及 4 个 `VCCIO`（Pins 20, 31, 42, 56，每引脚配 `0.1 μF`）；
   - `FT2232HL` `VPHY`（Pin 4）经独立磁珠 `FB2`（600 Ω @ 100 MHz）+ `4.7 μF // 0.1 μF`；
   - `FT2232HL` `VPLL`（Pin 9）经独立磁珠 `FB3`（600 Ω @ 100 MHz）+ `4.7 μF // 0.1 μF`；
   - `93LC56BT`、`TXU0304PWR` ×2 (`VCCA`)、`SN74LVC1G07`、`SN74LVC1G04` 及 LED 电源。
3. **`+1V8` 内核电源轨**：由 `FT2232HL` 内部 LDO 从 `VREGOUT`（Pin 49）输出，**外部连线至 3 个 `VCORE`（Pins 12, 37, 64）**，在 `VREGOUT` 放置 `4.7 μF` 滤波电容，并在每个 `VCORE` 引脚就近放置 `0.1 μF` 电容（严禁外接其他负载）。
4. **`VREF`（1.1 V ~ 5.5 V）**：来自 14-Pin JTAG 牛角座 Pin 2，经 `0.1 μF + 1 μF`（忌过大电容防热插拔浪涌）供 `U4 (TXU0304)` `VCCB`、经高阻 `10 kΩ` + `DMN2075U-7` 驱动 VREF 指示灯、并接至跳线座 `J4` 的 Pin 1。
5. **`VREF_U`（UART 目标电源）**：由 `J4` 跳线帽 Pin 2 输出，短接 Pin 1-2 时等于 `VREF`，短接 Pin 2-3 时等于 `+3V3`；经 `0.1 μF + 1 μF` 供 `U5 (TXU0304)` `VCCB`。

---

## 3. 核心器件官方核验引脚表

### 3.1 `U1: FT2232HL` (LQFP-64) 关键信号映射

| 引脚号 | 芯片引脚名 | 网络名 | 说明 |
| :--- | :--- | :--- | :--- |
| 1, 5, 11, 15, 25, 35, 47, 51 | `GND` | `GND` | 全部数字地 |
| 10 | `AGND` | `GND` | 模拟 PLL/PHY 地，就近接 L2 完整地平面 |
| 2, 3 | `OSCI`, `OSCO` | `XTAL_IN`, `XTAL_OUT` | 12.000 MHz 晶振 + 2× 27 pF 负载电容 |
| 4 | `VPHY` | `+3V3_PHY` | 经 `FB2` + `4.7 μF // 0.1 μF` 接 `+3V3` |
| 6 | `REF` | `FT_REF` | 经 `12.0 kΩ ±1%` 精密电阻接 GND |
| 7, 8 | `DM`, `DP` | `USB_D-`, `USB_D+` | 90 Ω 差分对经 `USBLC6-2SC6` 接 USB-C |
| 9 | `VPLL` | `+3V3_PLL` | 经 `FB3` + `4.7 μF // 0.1 μF` 接 `+3V3` |
| 12, 37, 64 | `VCORE` | `+1V8` | 接 `VREGOUT (Pin 49)`，每引脚就近 `0.1 μF` |
| 13 | `TEST` | `GND` | **必须直接接地** |
| 14 | `~RESET` | `FT_RESET_N` | `10 kΩ` 上拉至 `+3V3` + `0.1 μF` 对地 |
| 16, 17, 18, 19 | `ADBUS0~3` | `FT_TCK / FT_TDI / FT_TDO / FT_TMS` | Channel A JTAG 核心四线 → `U4 (TXU0304)` |
| 20, 31, 42, 56 | `VCCIO` | `+3V3` | 全部接 `+3V3`，每引脚就近 `0.1 μF` |
| 21 | `ADBUS4` | `VCCO_JTAG_ON` | UG908 VCCO 检测脚（`10 kΩ` 上拉至 `+3V3`） |
| 22 | `ADBUS5` | `JTAG_OE_B` | UG908 低有效缓冲使能 → `U7 (1G04)` 反相 → `U4 OE` |
| 23 | `ADBUS6` | `JTAG_POR_B` | UG908 预留 `POR_B`（引出测试点 `TP_POR`） |
| 24 | `ADBUS7` | `JTAG_SRST_B` | UG908 低有效复位（`10 kΩ` 上拉）→ `U6 (1G07)` → Pin 14 |
| 38, 39 | `BDBUS0`, `BDBUS1` | `FT_UART_TXD`, `FT_UART_RXD` | Channel B UART TXD/RXD → `U5 (TXU0304)` + TX/RX LED |
| 49, 50 | `VREGOUT`, `VREGIN` | `+1V8`, `+3V3` | 内部 3.3V→1.8V 稳压输出与输入，`VREGOUT` 配 `4.7 μF` |
| 60 | `~PWREN` | `FT_PWREN_N` | 低有效 USB 枚举就绪指示 → `D2 (READY 橙灯)` |
| 61, 62, 63 | `EEDATA / EECLK / EECS` | `EE_DATA / EE_CLK / EE_CS` | 连 `U3 (93LC56BT-I/OT)` |

### 3.2 其他关键 IC 官方核验引脚速查

- **`U2: TLV75533PDBVR` (SOT-23-5)**：`1:IN (+5V_F)`, `2:GND`, `3:EN (+5V_F)`, `4:NC`, `5:OUT (+3V3)`
- **`U3: 93LC56BT-I/OT` (SOT-23-6)**：`1:DO`（经 `2.2 kΩ` 接 `EE_DATA`）, `2:VSS (GND)`, `3:DI (EE_DATA)`, `4:CLK (EE_CLK)`, `5:CS (EE_CS)`, `6:VCC (+3V3)`
- **`U4 & U5: TXU0304PWR` (TSSOP-14)**：
  - `1:VCCA (+3V3)`, `2:A1`, `3:A2`, `4:A3`, `5:A4Y`, `6:NC`, `7:GND`
  - `8:OE (高有效)`, `9:NC`, `10:B4`, `11:B3Y`, `12:B2Y`, `13:B1Y`, `14:VCCB (VREF / VREF_U)`
- **`U6: SN74LVC1G07DBVR` (SOT-23-5, 开漏缓冲)**：`1:NC`, `2:A (JTAG_SRST_B)`, `3:GND`, `4:Y (经100Ω→PS_SRST_B)`, `5:VCC (+3V3)`
- **`U7: SN74LVC1G04DBVR` (SOT-23-5, 反相器)**：`1:NC`, `2:A (JTAG_OE_B)`, `3:GND`, `4:Y (JTAG_OE)`, `5:VCC (+3V3)`
- **`Q1: DMN2075U-7` (SOT-23, N-MOSFET)**：`1:G (VREF经10kΩ)`, `2:S (GND)`, `3:D (VREF LED 阴极)`
- **`D6: USBLC6-2SC6` (SOT-23-6)**：`1:I/O1 (USB_D+)`, `2:GND`, `3:I/O2 (USB_D-)`, `4:I/O2 (USB_D-)`, `5:VBUS (+5V_USB)`, `6:I/O1 (USB_D+)`
- **`D7 & D8: SRV05-4` (SOT-23-6)**：`1:IO1`, `2:GND`, `3:IO2`, `4:IO3`, `5:VCC (VREF / VREF_U)`, `6:IO4`

---

## 4. 对外接口引脚定义

### 4.1 `J2`: Xilinx 14-Pin 2.0 mm 防呆牛角座 (2×7 Box Header)

| 奇数脚 | 信号 | 偶数脚 | 信号 | 电气说明 |
| :---: | :--- | :---: | :--- | :--- |
| 1 | `GND` | 2 | `VREF` | 目标参考电压 (1.1V ~ 5.5V) |
| 3 | `GND` | 4 | `JTAG_TMS` | `U4 B3Y` 经 `R15 (33 Ω)` 输出 |
| 5 | `GND` | 6 | `JTAG_TCK` | `U4 B1Y` 经 `R13 (33 Ω)` 输出 |
| 7 | `GND` | 8 | `JTAG_TDO` | 目标板输入 → `U4 B4` |
| 9 | `GND` | 10 | `JTAG_TDI` | `U4 B2Y` 经 `R14 (33 Ω)` 输出 |
| 11 | `GND` | 12 | `NC` | 悬空（兼容标准 Xilinx 规范） |
| 13 | `GND` | 14 | `PS_SRST_B` | `U6` 开漏经 `R16 (100 Ω)` 输出 |

### 4.2 `J3`: 4-Pin 2.54 mm UART 排针 & `J4`: 3-Pin 电压选择跳线

- **`J3` (1×4, 2.54 mm)**：`Pin 1 = VREF_U`（参考电压输出/监控，不可给大功率负载供电）、`Pin 2 = UART_TXD`（调试器发 → 目标板 RX）、`Pin 3 = UART_RXD`（目标板 TX → 调试器收）、`Pin 4 = GND`。
- **`J4` (1×3, 2.54 mm 跳线帽)**：`Pin 1 = VREF`、`Pin 2 = VREF_U`（公共端）、`Pin 3 = +3V3`。

---

## 5. PCB 2 层紧凑型设计规范 (`60 mm × 30 mm`)

- **叠层与打样建议**：标准 2 层 FR4（**推荐 `1.0 mm` 板厚**以改善 USB 2.0 HS 差分对参考耦合，常规 `1.6 mm` 亦可稳定工作；沉金或无铅喷锡均可）。
- **走线与间距规范**：
  - **全板 45° 八方向走线**：所有外露走线拐角均为 `135°`（45° 倒角），**0 个 90° 直角、0 个锐角**；
  - **USB 2.0 HS 差分对**：零过孔全顶层走线（总长 `< 9 mm`，线宽 `0.20 mm`），底层 `B.Cu` 对应区域 (`X∈[7.5..16.5], Y∈[11.5..16.5]`) 及晶振下方严禁布线与摆件，留作完整连续 GND 参考面；
  - **ESD 低电感接地**：`D6 / D7 / D8` (`SRV05-4` / `USBLC6-2SC6`) Pin 2 (`GND`) 均向 SOT-23-6 腹腔中心打直通 GND 过孔（距周围焊盘 `0.425 mm`，无焊盘内打孔）；
  - **过孔与安全间距**：过孔 `0.55 mm / 0.30 mm`（外径/孔径），全板零 Via-in-Pad；最小线间距 `0.129 mm`，最小跨网过孔间距 `0.200 mm`。
- **双面布局流向**：
  - **顶层 (`F.Cu`)**：左端 `J1 (USB-C)` → `D6` → 中部 `U1 (FT2232HL)` + 上方 `Y1 (12MHz)` & `U3 (EEPROM)` + 下方 `U2 (LDO)` / `U7` / `U6` → 右上 `U5 (UART)` + `J3`/`J4`、右下 `U4 (JTAG)` + `R13~R18` + `D7`/`D9` → 右端 `J2 (2×7 2.0mm 牛角座)`；
  - **底层 (`B.Cu`)**：全部 0603 去耦电容（`C6~C18` 紧贴 `U1` 腹腔正下方、`C24~C30` 紧贴 `U4/U5` 下方）、上拉电阻与 5 个测试点（`TP1~TP5`）。

---

## 6. 完整预估 BOM（手焊友好 0603 版，约 ¥48 ~ ¥58）

| 位号 | 型号 / 规格 | 封装 | 数量 | 参考单价 |
| :--- | :--- | :--- | :---: | :---: |
| `U1` | `FT2232HL` | LQFP-64 (10×10, P0.5) | 1 | ¥26.0 |
| `U2` | `TLV75533PDBVR` (或 `ME6211C33M5G-N`) | SOT-23-5 | 1 | ¥1.5 |
| `U3` | `93LC56BT-I/OT` (16-bit 2Kbit) | SOT-23-6 | 1 | ¥2.5 |
| `U4, U5` | `TXU0304PWR` | TSSOP-14 (P0.65) | 2 | ¥10.0 |
| `U6` | `SN74LVC1G07DBVR` | SOT-23-5 | 1 | ¥0.4 |
| `U7` | `SN74LVC1G04DBVR` | SOT-23-5 | 1 | ¥0.2 |
| `Q1` | `DMN2075U-7` (或 `BSS138`) | SOT-23 | 1 | ¥0.3 |
| `D6` | `USBLC6-2SC6` | SOT-23-6 | 1 | ¥0.6 |
| `D7, D8` | `SRV05-4` | SOT-23-6 | 2 | ¥1.0 |
| `Y1` | `12.000 MHz ±20ppm 18pF` | SMD-3225-4P | 1 | ¥0.6 |
| `F1` | `500 mA / 6V` 自恢复保险丝 (PPTC) | 0805 | 1 | ¥0.3 |
| `FB1~FB3` | `600 Ω @ 100 MHz` 磁珠 | 0603 | 3 | ¥0.3 |
| `J1` | `USB Type-C 16-Pin` 母座 (`TYPE-C-31-M-12`) | SMD-16P | 1 | ¥1.2 |
| `J2` | `2×7 2.0 mm` 直插防呆牛角座 (Box Header) | THT-2x7-P2.0 | 1 | ¥1.0 |
| `J3, J4` | `1×4` & `1×3` 2.54 mm 排针 + 跳线帽 | THT-P2.54 | 2 | ¥0.4 |
| `D1~D5` | 0603 LED（绿/橙/蓝/黄/青） | 0603 | 5 | ¥0.5 |
| `R*, C*` | 0603 贴片电阻（含 `12kΩ 1%`、`5.1kΩ 1%`）与 MLCC 电容 | 0603 | ~45 | ¥2.5 |
| **合计** | — | — | — | **约 ¥49 ~ ¥55** |
