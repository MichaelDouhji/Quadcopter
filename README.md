# Custom X-Configuration Quadcopter & Flight Controller

From-scratch 4th-year Mechatronics Engineering project (HIAST): a 450 mm diagonal X-configuration quadcopter with a custom STM32 flight controller, dual MPU-6050 IMUs, Kalman-based state estimation, and cascaded pole-placement angular-rate control.

![Quadcopter Photo](docs/images/Drone_re.jpg)

## Table of Contents
- [System Overview](#system-overview)
- [Hardware, Schematic & Footprint](#hardware-schematic--footprint)
- [Estimation & Control Architecture](#estimation--control-architecture)
- [Mechanical & Structural Verification](#mechanical--structural-verification)
- [Lessons Learned & Known Limitations](#lessons-learned--known-limitations)
- [Repository Layout](#repository-layout)

## System Overview
- **Frame & Propulsion:** 450 mm X-frame, 3D-printed arms (~26 g each), LHI 2212 920KV brushless motors, 1045 propellers, 3S LiPo (~620 g thrust/motor class).
- **Electronics Mass:** ~130 g total electronics budget (including ESCs).
- **Coordinate Frame:** North-East-Down (NED) convention (`+z` downward).
- **Full Arabic Report:** [`docs/report-arabic.pdf`](docs/report-arabic.pdf) (equations, derivations, and test logs).

## Hardware, Schematic & Footprint
The flight controller pairs an STM32F4 MCU (with ESP32/radio link interface, UART GPS, PWM ESC outputs on `TIM3`, and ultrasonic input capture on `TIM2`) alongside a separate power distribution board (PDB).

### Schematic
![Flight Controller Schematic](docs/images/schematic.png)
- Source/export reference: [`hardware/schematic.pdf`](hardware/schematic.pdf)

### PCB & PDB Footprints
| Board / View | Visual | Notes |
|---|---|---|
| Flight Controller 3D View | ![PCB 3D](docs/images/pcb_3dview.png) | Assembled flight controller 3D render |
| Flight Controller Top Copper | ![PCB Top](docs/images/PCB_TOP.png) | Component placement & routing |
| Flight Controller Bottom Copper | ![PCB Bottom](docs/images/PCB_BOT.png) | Return paths & secondary routing |
| PDB 3D View | ![PDB 3D](docs/images/dis_3dview.png) | Battery input & ESC distribution |
| PDB Top Copper | ![PDB Top](docs/images/PDB_TOP.png) | PDB top copper & routing |
| PDB Bottom Copper | ![PDB Bottom](docs/images/PDB_BOT.png) | PDB bottom copper & return paths |
| PDB Layout | ![PDB Layout](docs/images/distr_uo.png) | Pad/footprint reference |

## Estimation & Control Architecture
- **Dual-IMU Fusion:** Primary and secondary MPU-6050 sensors (`I2C1` / `I2C3`, `AD0` low/high) fused with a 3-state attitude Kalman filter (`AttitudeKF_t`) for roll/pitch and bias tracking, plus yaw prediction/gating.
- **Interrupt Discipline:** `TIM4` ISR only sets `tim4_tick_flag`; IMU reads, Kalman updates, ZUPT, GPS gating, and control mixing run in `main()`.
- **Control Loop:** Cascaded pole-placement angular-rate controller with anti-windup and slew-rate-limited PWM output.
- **Failsafe:** Frame timeout zeroing/disarming (`STM32_Check_Frame_Timeout`) and hardware/software kill gating.

## Mechanical & Structural Verification
![Arm FEA Deformation](docs/images/deform2.png)
- Static structural check on the 3D-printed arm prior to flight (add your exact load case, material, and boundary conditions here).

## Lessons Learned & Known Limitations
- **No Battery Voltage Measurement or Compensation:** Battery pack voltage is not sensed by the ADC or fed into the motor/thrust model. As the LiPo sags under load or discharges across a flight, thrust per PWM duty cycle drops—shifting hover throttle (`THROTTLE_HOVER`) and degrading disturbance rejection.
- **Mechanical & Acoustic Vibrations:** Prop/motor imbalance and frame harmonics couple into the accelerometers, inflating accelerometer noise (`R_accel`), risking clipping/aliasing during throttle transients, and requiring conservative filtering (`DLPF`, Kalman tuning) and bench-gated altitude hold (`ENABLE_ALT_HOLD`).
- **Next Hardware Revisions:** Add a voltage divider + ADC channel for sag compensation, verify soft-mounting/isolation on both IMUs, and reconcile any remaining bench-only overrides before autonomous outdoor flights.

## Repository Layout
```text
├── README.md
├── .gitignore
├── firmware/
├── hardware/
└── docs/
