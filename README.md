# WebHIL Studio — Live Hybrid OSM + Satellite-AI 3D Autonomous HIL & WebSerial MCU Bridge

**Live Browser Demo:** https://ali45-max.github.io/webhil-studio/

**WebHIL Studio** brings real-world OpenStreetMap road networks, **Overture Maps** satellite-AI building footprints (via serverless PMTiles HTTP Range requests), 360° LiDAR, A* street routing, EKF pose estimation, online fault-adaptive steering control, and direct Chrome/Edge **WebSerial** STM32/ESP32 Hardware-in-the-Loop simulation into a single zero-install Three.js PBR 3D web app.

Companion web edition to [`ali45-max/stm32-autonomous-hil-sim`](https://github.com/ali45-max/stm32-autonomous-hil-sim) — porting its live OSM ENU vector map projection (`gps_map_engine.py`) directly into Three.js (`PCFSoftShadowMap`, selective `UnrealBloomPass`, Esri `Z=18` satellite underlay toggle, and Chaikin-smoothed mitered road ribbons) so anyone can load any city or GPS coordinate on Earth in one click without Python, PyOpenGL, or OpenOCD setup.

## Key Capabilities

- **Hybrid OpenStreetMap + Overture Satellite-AI 3D Cities:** Search any city, street, or `lat, lon` (or pick *Ortaköy Istanbul*, *Isartor Munich*, *Gaziantep*, *Shibuya Tokyo*). Fetches live OSM street networks + landuse (`water`, `park`, `footway`) and fills unmapped regions directly from Overture Maps `buildings.pmtiles` (Microsoft/Google/Meta AI satellite footprints) via HTTP Range Requests, extruded with soft shadows and architectural glass facades.
- **3 Base Modes (`Base: Vector Urban` / `Satellite` / `Clean CAD`):** Switch cleanly between procedural vector urban parks/water, `Z=18` Esri World Imagery aerial tiles aligned to exact ENU coordinates, or clean CAD grid.
- **Interactive Street A\* Routing & Obstacle Rerouting:** Click any road on the 3D map to move the destination beacon; `Shift + Click` (or click **Drop Crate**) to place road hazards and watch A* dynamically reroute around blocked city blocks.
- **Live Hardware Fault Injection (`Adaptive Brain` vs `Classical PID`):**
  - **Flip Steer:** Simulates inverted steering servo wiring mid-drive. Classical PID diverges into buildings; **Adaptive Brain** runs an online reafference polarity estimator (`estSteerCorr` crossing smoothly from `+1.00` to `-1.00 (ADAPTED!)`) to stabilize without manual reset.
  - **Power -65% / Jam GPS & LiDAR:** Real-time EKF uncertainty (`±σ`) expansion and throttle compensation testing.
- **Zero-Driver USB WebSerial MCU Bridge (`921600` baud):** Connect any STM32, ESP32, or Arduino directly from Chrome/Edge.
  - **Browser -> MCU (30 Hz):** `$HIL,<v>,<frontLidar>,<leftLidar>,<rightLidar>,<ekfX>,<ekfZ>\n`
  - **MCU -> Browser:** CSV `<throttle>,<steer>\n` (e.g. `0.45,-0.22`) or JSON `{"throttle":0.45,"steer":-0.22}\n`

## Minimal STM32 / ESP32 / Arduino Test Sketch

Flash this sketch to test physical Hardware-in-the-Loop control straight from the browser:

```cpp
void setup() {
  Serial.begin(921600);
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    if (line.startsWith("$HIL,")) {
      float v = 0, front = 26, left = 26, right = 26;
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
2. **GitHub Pages:** Push this folder (`index.html`, `osm_map.js`, `sim_engine.js`, `webgl_view.js`, `webserial_hil.js`) to a GitHub repository and enable **Settings -> Pages -> Deploy from branch (`main` / `/root`)**. Works immediately over HTTPS (including WebSerial + OpenStreetMap fetches).
