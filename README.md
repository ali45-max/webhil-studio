# WebHIL Studio — Browser 3D Autonomous HIL & STM32F407 WebSerial Bridge

**Live Browser Demo:** https://ali45-max.github.io/webhil-studio/

**WebHIL Studio** is a browser-based 3D Hardware-in-the-Loop (HIL) simulator built with Three.js and Chrome WebSerial. It pulls live street networks from OpenStreetMap, fills missing building footprints from Overture Maps (`buildings.pmtiles`), runs 360° LiDAR, A* routing, kinematic MPC U-turns, and a 5-state Extended Kalman Filter in the browser, and connects directly over USB CDC (`921600` baud) to an **STM32F407G-DISC1** board.

Companion web edition to [`ali45-max/stm32-autonomous-hil-sim`](https://github.com/ali45-max/stm32-autonomous-hil-sim) — moving the desktop Python/OpenOCD simulator into static browser ES modules so anyone can test a city or plug in an STM32F407 without local setup.

![WebHIL Studio Live Demo — Satellite Bypass, Flip-Steer D2Q9 Adaptation & Shibuya Teleport](assets/webhil_demo.gif)

![Paris Arc de Triomphe — Live OSM + Overture 3D Skyline, A* & STM32 VCU Telemetry](assets/paris_wide_hil.png)

![Ortaköy, Istanbul — Satellite Z=18, Hazard Recovery & D2Q9 Flip-Steer (-1.00 ADAPTED!)](assets/ortakoy_wide_adapted.png)

## What It Does

- **Live OpenStreetMap + Overture 3D Cities:** Load *Ortaköy Istanbul*, *Isartor Munich*, *Gaziantep*, *Shibuya Tokyo*, or search any city / `lat, lon`. Fetches OSM roads and landuse (`water`, `park`, `footway`) plus Overture Maps `buildings.pmtiles` via HTTP Range requests, with 3 base modes (`Vector Urban`, `Esri Z=18 Satellite`, `Clean CAD`).
- **STM32F407VGTx VCU Register Model (`stm32_vcu.js`):** Software twin of [`firmware/Src/main.cpp`](https://github.com/ali45-max/stm32-autonomous-hil-sim/blob/main/firmware/Src/main.cpp) used in standalone browser mode:
  - `DAC1->DHR12L1` (`23200` deadband jump, `24000..56000` clamp, `+320/-450` per 10 ms slew limiter)
  - `PA6` direction safety lockout (ramps DAC to `0` before reversing polarity)
  - `TIM4` stepper steering (`±6400` steps) & preloaded brake actuator (`4000..4800` steps)
  - `TIM3` quadrature encoder (`0.0185 m/tick`), watchdog timeout, and **`HW E-Stop Lockout [E]`**
- **5-State Extended Kalman Filter (`ExtendedKalmanFilter5`):** State `X = [x, z, yaw, v, yawRate]^T` fusing encoder ticks, gyro yaw rate, and GPS. Clicking **Jam GPS/LiDAR** cuts GPS updates so the EKF dead-reckons on IMU + encoder and expands uncertainty (`±σ`) live.
- **Autonomy & Fault Injection (`sim_engine.js` & `d2q9_cortex.js`):**
  - Speed-adaptive Anti-Orbit Pure Pursuit, in-place braking MPC U-turns, lateral obstacle bypass (`Drop Crate` / `Shift + Click`), `REVERSE_RECOVER -> RECOVER_TURN`, and dynamic AEB stopping checks.
  - **Flip Steer** reverses steering polarity mid-run so you can compare Classical PID against the `16×16` D2Q9 reafference polarity estimator (`+1.00 -> -1.00 (ADAPTED!)`).
  - **Power -65%** injects actuator power loss; the center waveguide scales throttle gain (`-> 2.00x`) so the DAC output compensates.

## Physical STM32F407G-DISC1 USB-CDC Firmware (`firmware_stm32f407_usb/`)

Tested live on an **STM32F407G-DISC1** over Chrome WebSerial (`USB_OTG_FS` Micro-USB `CN5`, `168 MHz` PLL / `48 MHz` USB, `~5 KB` flash, plain CMSIS registers without HAL).

- **Firmware Source & Prebuilt Binaries:**
  - [`firmware_stm32f407_usb/Src/main.cpp`](firmware_stm32f407_usb/Src/main.cpp) — 100 Hz on-chip control loop + VCU DAC/stepper state machine
  - [`firmware_stm32f407_usb/Src/usb_cdc_fs.cpp`](firmware_stm32f407_usb/Src/usb_cdc_fs.cpp) — `USB_OTG_FS` CDC Virtual COM driver (`PA11/PA12`)
  - [`firmware_stm32f407_usb/build/webhil_stm32f407_usb.elf`](firmware_stm32f407_usb/build/webhil_stm32f407_usb.elf) & `.bin` — compiled with `arm-none-eabi-g++` (`build.ps1`)
- **Hardware I/O Mapping (STM32F407G-DISC1):**
  - `PA4` (`DAC1_OUT1`): live analog throttle voltage (`0.00 V` idle/E-Stop, `~1.1–2.6 V` under load)
  - `PA6`: motor direction pin (protected by zero-crossing DAC ramp)
  - `PD12` (Green): left turn indicator / E-Stop hazard
  - `PD13` (Orange): forward headlights (fast warning pulse when obstacle `< 5 m`)
  - `PD14` (Red): brake lamp / E-Stop / right turn indicator
  - `PD15` (Blue): reverse lamp & live USB RX packet activity
- **WebSerial Protocol (`921600` baud, newline-delimited ASCII):**
  - **Browser -> STM32:** `$HIL,<v>,<fMin>,<lMin>,<rMin>,<alphaDeg>,<distGoal>,<hb>,<cmd>,<rpmStep>,<steerSteps>,<sig>,<estop>\n`
  - **STM32 -> Browser:** `$VCU,<dac>,<steerCur>,<brakeCur>,<enc>,<estop>,<dir>\n`

## Run Locally

```bash
python -m http.server 8765
```

Open `http://localhost:8765/` in Chrome or Edge (no build step required).
