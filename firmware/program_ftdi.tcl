# Vivado Tcl Script: Program FT2232HL 93LC56BT-I/OT EEPROM (AMD/Xilinx UG908)
# Usage: Launch Vivado Tcl Shell, cd to firmware/, and run: source program_ftdi.tcl

puts "============================================================="
puts " Programming FT2232HL EEPROM for Xilinx JTAG + UART Debugger "
puts " Ensure ONLY this FT2232H board is plugged into USB!         "
puts "============================================================="

program_ftdi -write \
    -ftdi FT2232H \
    -serial HS3U0001 \
    -vendor "Xilinx" \
    -board "JTAG-UART-FT2232H" \
    -desc "Custom FT2232H JTAG+UART Debugger"

puts "Done! Please UNPLUG and REPLUG the USB-C cable, then run: program_ftdi -read"
