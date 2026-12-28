#! /bin/bash
# Start an OpenOCD server for the RP2040 on a debug probe.
# OPENOCD_INTERFACE: probe config. picoprobe.cfg exists in the Raspberry Pi
# OpenOCD fork; upstream OpenOCD >= 0.12 uses cmsis-dap.cfg for debugprobe.

openocd -f "interface/${OPENOCD_INTERFACE:-picoprobe.cfg}" -f target/rp2040.cfg -s tcl "$@"
