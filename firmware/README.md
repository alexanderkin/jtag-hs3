# EEPROM 烧录与调试配置指南 (AMD UG908 / OpenOCD)

本目录提供配套的 **AMD/Xilinx 官方 `program_ftdi` 烧录脚本** 与 **OpenOCD 配置文件**。

---

## 1. 使用 Vivado 官方 `program_ftdi` 烧录 EEPROM（推荐，一次烧录永久生效）

1. 将焊接并通过上电冒烟测试的调试器通过 USB-C 线插入电脑（确保电脑上**仅插入这一块** FT2232H 设备，避免误刷其他板卡）。
2. 在空白 `93LC56BT-I/OT` 状态下，设备管理器中应能看到 `USB Serial Converter A` 与 `USB Serial Converter B`（VID `0x0403`, PID `0x6010`）。
3. 打开 **Vivado Tcl Shell**（Windows 开始菜单搜索 `Vivado 202x.x Tcl Shell`），运行：
   ```tcl
   source program_ftdi.tcl
   ```
   或直接执行单行命令：
   ```bash
   program_ftdi -write -ftdi FT2232H -serial HS3U0001 -vendor "Xilinx" -board "JTAG-UART-FT2232H" -desc "Custom FT2232H JTAG+UART Debugger"
   ```
4. 烧录成功后**拔掉 USB-C 线并重新插入**。
5. 验证：
   - 运行 `program_ftdi -read` 查看已写入的配置信息；
   - 打开 Vivado Hardware Manager → `Open Target` → `Auto Connect`，即可原生识别为 Xilinx FTDI JTAG 调试器；
   - 打开设备管理器 / 串口助手，即可看到 Channel B 对应的独立 COM 串口（支持最高 12 Mbps，与 Vivado JTAG 同时使用互不干扰）。

> **提示**：烧录完成后请勿再使用 `FT_PROG` 覆盖修改，以免破坏 Vivado 识别标识区。如需重新烧录，再次运行 `program_ftdi -erase` 后重新 `-write` 即可。

---

## 2. 使用 OpenOCD（可选）

如果需要在 Linux/Windows 下用 OpenOCD 调试 Zynq / RISC-V 软核 / FPGA，可直接引用本目录的 `openocd_ft2232h_jtag.cfg`：

```bash
openocd -f firmware/openocd_ft2232h_jtag.cfg -c "adapter speed 15000; init; scan_chain"
```
