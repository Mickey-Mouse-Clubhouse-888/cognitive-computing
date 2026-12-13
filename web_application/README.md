# NavAI — Rover Control Center

Web dashboard for controlling and monitoring the **NavAI** autonomous rover.

## Current Status
- **Joystick Control** — Implemented (analog drag/touch joystick, keyboard `WASD`/Arrow keys, quick D-pad, max motor power slider, differential-drive wheel preview, E-STOP, live command stream, and configurable Simulation / WebSocket / HTTP motor transport).
- **Navigation** — Tab ready (empty placeholder awaiting sensors).
- **Mapping** — Tab ready (empty placeholder awaiting sensors; ready for HTML5 Canvas + WebSocket real-time 2D SLAM/LiDAR rendering).
- **AI Explanation** — Tab ready (empty placeholder awaiting XAI module).
- **Admin Dashboard** — Tab ready (empty placeholder).

## How to Run
- **Fastest way**: Double-click `index.html` to open directly in Chrome, Edge, or Firefox.
- **Or serve locally** (recommended when testing across phone/laptop on the same Wi-Fi):
  ```bash
  python -m http.server 8080
  ```
  Then open `http://localhost:8080` (or `http://<your-laptop-ip>:8080` on a phone).

## Connecting to Your Car Motor Controller
Click the **Simulation Mode** button in the top-right bar to switch transport modes:

1. **WebSocket (`ws://192.168.4.1/ws`)** — Best for smooth real-time control (and future real-time mapping). Sends JSON packets at your configured Hz (default 20 Hz):
   ```json
   {
     "type": "drive",
     "cmd": "FORWARD",
     "x": 0.0,
     "y": 0.85,
     "left": 64,
     "right": 64,
     "leftPwm": 163,
     "rightPwm": 163,
     "speed": 75,
     "estop": false
   }
   ```
2. **HTTP POST (`http://192.168.4.1/move`)** — Sends the same JSON object in the POST body.
3. **HTTP GET (`http://192.168.4.1/move`)** — Sends query parameters:
   ```
   /move?dir=forward&speed=75&left=64&right=64&x=0&y=0.85
   ```

> **Note for HTTP mode (CORS):** If your ESP32 or Raspberry Pi runs on a different IP/port from the website, include `Access-Control-Allow-Origin: *` in your car server's HTTP response headers.

## Can Pure HTML/CSS/JS Handle Real-Time Mapping Later?
Yes — in fact, it is ideal for it:
- **WebSockets** stream live LiDAR / ultrasonic / odometry frames from the car at 10–30+ Hz with very low latency.
- **HTML5 `<canvas>`** (or WebGL) draws thousands of map points and occupancy grid cells directly at 60 FPS without any frontend framework overhead.
- When your mapping module is ready, you can drop a `<canvas id="mapCanvas">` directly inside `#panel-mapping` and add a `js/mapping.js` file.
