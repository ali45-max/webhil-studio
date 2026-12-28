# WebHIL Studio — Zero-Install 3D Autonomous HIL & STM32F407 WebSerial Bridge

**Live Browser Demo:** https://ali45-max.github.io/webhil-studio/

**WebHIL Studio** brings real-world OpenStreetMap road networks, serverless **Overture Maps** satellite-AI building footprints, 360° LiDAR, A* + kinematic MPC U-Turn planning, a **5-state Extended Kalman Filter**, an **STM32F407VGTx VCU register twin**, and direct Chrome/Edge **WebSerial (`921600` baud)** MCU streaming into a single zero-install Three.js PBR 3D web app.

Companion web edition to [`ali45-max/stm32-autonomous-hil-sim`](https://github.com/ali45-max/stm32-autonomous-hil-sim) — porting its bare-metal STM32 actuator firmware logic (`firmware/Src/main.cpp`), 5-state EKF (`ekf_navigation.py`), and driving stack (`main_sim.py` / `autonomy_stack.py`) directly to the browser without Python, PyOpenGL, ROS, or OpenOCD.

![WebHIL Studio Live Demo — Satellite Bypass, Flip-Steer D2Q9 Adaptation & Shibuya Teleport](assets/webhil_demo.gif)

![Paris Arc de Triomphe — Live OSM + Overture 3D Skyline, A* & STM32 VCU Telemetry](assets/paris_wide_hil.png)

![Ortaköy, Istanbul — Satellite Z=18, Hazard Recovery & D2Q9 Flip-Steer (-1.00 ADAPTED!)](assets/ortakoy_wide_adapted.png)

## Key Capabilities

- **Hybrid OpenStreetMap + Overture Satellite-AI 3D Cities:** Search any city, street, or `lat, lon` (or pick *Ortaköy Istanbul*, *Isartor Munich*, *Gaziantep*, *Shibuya Tokyo*). Fetches live OSM streets + landuse (`water`, `park`, `footway`) and fills unmapped building blocks via Overture Maps `buildings.pmtiles` HTTP Range Requests with Three.js soft shadows and architectural glass facades.
- **3 Base Map Modes (`Vector Urban` / `Satellite` / `Clean CAD`):** Switch cleanly between procedural vector landuse, `Z=18` Esri World Imagery aerial tiles aligned to ENU coordinates, or clean CAD grid.
- **Authentic STM32F407VGTx VCU Register Twin (`stm32_vcu.js`):** Direct software port of [`firmware/Src/main.cpp`](https://github.com/ali45-max/stm32-autonomous-hil-sim/blob/main/firmware/Src/main.cpp) driving every control cycle:
  - `DAC1->DHR12L1` (`23200` deadband jump, `24000..56000` clamp, `+320/-450` per 10 ms slew limiter)
  - `PA6` Hardware Direction Lockout (ramps DAC smoothly to `0` before reversing motor polarity)
  - `TIM4` stepper steering (`±6400` steps) & preloaded brake actuator (`4000..4800` steps)
  - `TIM3` quadrature encoder ticks (`0.0185 m/tick`), `TIM1` Hall period, and `300`-tick communication Watchdog + **`HW E-Stop Lockout [E]`**
- **5-State Extended Kalman Filter (`ExtendedKalmanFilter5`):** Models `X = [x, z, yaw, v, yawRate]^T` fusing `TIM3` encoder ticks, 6-axis gyro yaw rate, and GPS fixes. Toggle **Jam GPS/LiDAR** to cut GPS and watch live IMU+Encoder dead-reckoning covariance swell (`±σ`) before snapping cleanly back on GPS lock.
- **Driving Stack + `16×16` D2Q9 Reafference Cortex (`sim_engine.js` & `d2q9_cortex.js`):**
  - Speed-adaptive **Anti-Orbit Pure Pursuit**, **in-place braking MPC U-Turn** when targets lie `> 95°` behind (`MPC U-Turn Trap` or clicking any road behind the car), **`REVERSE_RECOVER -> RECOVER_TURN`** (`55°/95°` escalation), OSM road-centering pull, and dynamic AEB stopping distance checks.
  - **Flip Steer:** Click mid-turn to reverse steering polarity — `D2Q9Cortex` switches active waveguide channel (`steerPolarity` `+1.00 -> -1.00 (ADAPTED!)`) with zero crashes.
  - **Power -65%:** Injects actuator power deficit — center waveguide raises throttle gain (`-> 2.00x`) so the STM32 DAC compensates smoothly.
- **Zero-Driver USB WebSerial Bridge (`921600` baud):** Connect STM32, ESP32, or Arduino straight from Chrome/Edge.
  - **Browser -> MCU:** `$HIL,<v>,<fMin>,<lMin>,<rMin>,<ekfX>,<ekfZ>,<hb>,<cmd>,<rpmStep>,<steerSteps>,<sig>\n`
  - **MCU -> Browser:** Supports raw STM32 VCU frames (`$VCU,<dac>,<steerCur>,<brakeCur>,<enc>,<estop>\n`), CSV (`<throttle>,<steer>\n`), or JSON (`{"throttle":0.45,"steer":-0.22}\n`).

## Minimal STM32 / ESP32 / Arduino Test Sketch

Flash this sketch to close a real microcontroller hardware loop straight from the browser (`USB MCU HIL` mode):

```cpp
void setup() {
  Serial.begin(921600);
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    if (line.startsWith("$HIL,")) {
      float v = 0, front = 28, left = 28, right = 28;
      sscanf(line.c_str(), "$HIL,%f,%f,%f,%f", &v, &front, &left, &right);

      float throttle = (front < 5.0f) ? 0.10f : 0.65f;
      float steer = (front < 10.0f) ? (left > right ? -0.45f : 0.45f) : 0.0f;

      Serial.print(throttle, 2);
      Serial.print(",");
      Serial.println(steer, 2);
    }
  }
}
```

## Run Locally or Deploy to GitHub Pages

1. **Local static server (no build step):**
   ```bash
   python -m http.server 8765
   ```
   Open `http://localhost:8765/` in Chrome or Edge.
2. **GitHub Pages:** Static ES modules (`index.html`, `sim_engine.js`, `stm32_vcu.js`, `d2q9_cortex.js`, `osm_map.js`, `webgl_view.js`, `webserial_hil.js`) deploy directly from `main` over HTTPS (enabling Chrome `WebSerial`).
