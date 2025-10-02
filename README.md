# FPGA-based I²C Address Translator

## Objective
This project implements an **FPGA-based I²C address translator** that allows a single device’s I²C address to be remapped dynamically. It lets multiple devices with the same default address operate on the same I²C bus.

---

## Features
- Acts as:
  - **I²C Slave** on the system bus (towards the Master).
  - **I²C Master** towards the target device.
- Translates one device’s I²C address at a time.
- Maintains **data integrity** for both Read and Write operations.
- Supports standard I²C timing:
  - Standard Mode (100 kHz)
  - Fast Mode (400 kHz)
- Designed using FPGA-friendly logic:
  - Finite State Machines (FSMs)
  - Shift Registers
  - Counters