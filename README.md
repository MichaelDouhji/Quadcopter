# Quadcopter

From-scratch X-configuration quadcopter project for a custom STM32 flight controller, dual MPU-6050 Kalman filter, and pole-placement angular-rate control.

## Repository layout

```text
firmware/
  Core/
    Inc/     STM32 application and sensor/parser headers
    Src/     STM32 application and sensor/parser source files
  cube/      Optional STM32Cube HAL configuration reference
hardware/
  pcb-project/  KiCad, EasyEDA, or Altium source files
  gerbers/      Optional manufacturing outputs
docs/
  images/       Quad photos, PCB renders, diagrams, and plots
```

The firmware files currently provide a source-tree scaffold only. Add the project-specific STM32 HAL configuration and implementations before building or flying; sensor drivers, parsing, and flight-control behavior are not implemented here. Hardware PDFs, PCB sources, Gerbers, and report assets should be added when available.
