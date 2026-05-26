# IonDrive FSM Controller (FPGA, SystemVerilog)

A 10-state finite-state-machine controller for a simulated ion-drive engine,
implemented in SystemVerilog and verified in hardware on the Terasic DE10-Lite
(Intel MAX 10 10M50DAF484C7G). The FSM corrects spacecraft heading via
opposing thrusters (azimuthal then polar), then ramps an ion engine through
heating-coil, RF-ionization, and high-voltage-field stages.

## What this project demonstrates

- **SystemVerilog RTL design**: packed `typedef struct` (`HDNG`), parameterized
  modules (`SpecialDReg #(N)`), `always_ff` / `always_comb` discipline.
- **FSM design**: 10-state controller with clearly separated next-state,
  output, and datapath logic.
- **Hierarchical design**: reusable `SpecialDReg` (D-register with configurable
  reset value) and `heading` (angle counter) submodules.
- **Bring-up & physical validation**: a `IonDrive_pv` top wrapper maps the core
  to DE10-Lite KEYs, SWs, LEDs, and six 7-segment displays via an
  ASCII-to-7-segment decoder.
- **Verification**: self-checking testbench (`IonDriveTB`) drives a heading
  delta, waits for `PHI_STOP`, asserts the final heading matches the desired
  heading, then exercises engine ramp-up via `AP`/`ITH`. A per-cycle CSV log
  (`ion_drive_log.csv`) captures every state transition and output for
  off-line inspection.

## Architecture

```
                              +--------+
        clk,reset,AP,ITH ---->|        |---- HC[7:0]  (heating coil)
   AH (actual heading)   ---->|IonDrive|---- RF[7:0]  (RF ionization)
   DH (desired heading)  ---->|  core  |---- HF[7:0]  (high-voltage field)
                              |        |---- UP/DN/RT/LT (thrusters)
                              +--------+---- State[3:0]
```

**FSM states**

| State           | Purpose                                                |
|-----------------|--------------------------------------------------------|
| `IDLE`          | Wait for command; decide heading correction vs run    |
| `THETA_START`   | Fire opposing thruster to start yaw rotation          |
| `THETA_RUN`     | Count yaw error toward zero                           |
| `THETA_STOP`    | Fire counter-thruster to halt yaw                     |
| `ANGLE_CHECK`   | Decide whether polar correction is needed             |
| `PHI_START/RUN/STOP` | Same sequence for pitch axis                     |
| `RUN`           | Aperture open: light off all three engine coils       |
| `INC`           | `ITH` asserted: increment HC/RF/HF together           |

## Files

| File | Contents |
|------|----------|
| `IonDrive.sv` | `IonDrive` core FSM, `IonDrive_pv` DE10-Lite wrapper, `SpecialDReg`, `heading`, and the `IonDriveTB` testbench |
| `ion_drive_log.csv` | Per-cycle simulation log produced by the testbench |
| `IonDrive_pv.sof` | Compiled Quartus bitstream for the DE10-Lite |

> The `ASCII27Seg` decoder referenced by `IonDrive_pv` lives in the shared
> utility library that ships with the lab framework.

## Simulating

Tested with ModelSim / QuestaSim:

```tcl
vlog IonDrive.sv
vsim -c -do "run -all; quit" work.IonDriveTB
```

Expected console output ends with `HEADING TEST PASSED`. A fresh
`ion_drive_log.csv` is written to the simulation directory.

## Building for DE10-Lite

Open the Quartus project (or create one targeting `10M50DAF484C7G`), add
`IonDrive.sv` and the DE10-Lite golden-top, set `IonDrive_pv` as the top
entity, then compile and program with the Quartus Programmer. Pin map
matches the DE10-Lite User Manual: KEY0 = clk, SW0 = reset, SW1 = AP,
KEY1 = ITH; thrusters on LEDR[3:0]; HC/RF/HF on HEX0..HEX5.

## Status

Hardware-verified on a Terasic DE10-Lite — heading correction and engine
ramp behave as described above on real silicon.
