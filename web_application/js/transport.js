(function (global) {
  "use strict";

  const STORAGE_KEY = "navai_transport_cfg_v1";

  class MotorTransport {
    constructor({ onStatus, onLog } = {}) {
      this.onStatus = onStatus || function () {};
      this.onLog = onLog || function () {};

      this.config = this.loadConfig();
      this.ws = null;
      this.status = "sim";
      this.lastSendTime = 0;
      this.lastPacketKey = "";
      this.httpInFlight = false;
      this.heartbeatTimer = null;
    }

    loadConfig() {
      const defaults = {
        mode: "sim", // 'sim' | 'ws' | 'http-post' | 'http-get'
        endpoint: "ws://192.168.4.1/ws",
        sendRateHz: 20,
      };
      try {
        const raw = localStorage.getItem(STORAGE_KEY);
        if (!raw) return defaults;
        return Object.assign({}, defaults, JSON.parse(raw));
      } catch (_) {
        return defaults;
      }
    }

    saveConfig(nextConfig) {
      this.config = Object.assign({}, this.config, nextConfig);
      try {
        localStorage.setItem(STORAGE_KEY, JSON.stringify(this.config));
      } catch (_) {
        // Ignore storage errors in restricted environments
      }
    }

    getConfig() {
      return Object.assign({}, this.config);
    }

    connect() {
      this.disconnect();
      const { mode, endpoint } = this.config;

      if (mode === "sim") {
        this.setStatus("sim", "Simulation Mode");
        this.onLog("sim", "Simulation mode active. Commands logged locally.");
        return;
      }

      if (mode === "ws") {
        if (!endpoint || !/^wss?:\/\//i.test(endpoint)) {
          this.setStatus("error", "Invalid WS URL");
          this.onLog("err", "WebSocket URL must start with ws:// or wss://");
          return;
        }
        this.setStatus("connecting", "Connecting WS...");
        this.onLog("warn", `Opening WebSocket to ${endpoint}`);

        try {
          const socket = new WebSocket(endpoint);
          this.ws = socket;

          socket.onopen = () => {
            if (this.ws !== socket) return;
            this.setStatus("connected", "WS Connected");
            this.onLog("tx", `WebSocket connected: ${endpoint}`);
          };

          socket.onclose = () => {
            if (this.ws !== socket) return;
            this.setStatus("error", "WS Disconnected");
            this.onLog("warn", "WebSocket closed.");
          };

          socket.onerror = () => {
            if (this.ws !== socket) return;
            this.setStatus("error", "WS Error");
            this.onLog("err", `Could not reach ${endpoint}`);
          };

          socket.onmessage = (event) => {
            this.onLog("sim", `RX ← ${event.data}`);
          };
        } catch (err) {
          this.setStatus("error", "WS Failed");
          this.onLog("err", `WebSocket error: ${err.message}`);
        }
        return;
      }

      if (mode === "http-post" || mode === "http-get") {
        if (!endpoint || !/^https?:\/\//i.test(endpoint)) {
          this.setStatus("error", "Invalid HTTP URL");
          this.onLog("err", "HTTP endpoint must start with http:// or https://");
          return;
        }
        const label = mode === "http-post" ? "HTTP POST Ready" : "HTTP GET Ready";
        this.setStatus("connected", label);
        this.onLog("tx", `${label}: ${endpoint}`);
      }
    }

    /**
     * Probe default ESP32 AP endpoint (http://192.168.4.1/) and auto-connect if reachable.
     * Runs when in Simulation mode OR when WebSocket failed on the default 192.168.4.1 host.
     */
    async autoDetectEsp32(baseUrl = "http://192.168.4.1") {
      const isDefaultWs =
        this.config.mode === "ws" &&
        typeof this.config.endpoint === "string" &&
        this.config.endpoint.includes("192.168.4.1");

      if (this.config.mode !== "sim" && !isDefaultWs) return false;

      const controller = new AbortController();
      const timeoutId = setTimeout(() => controller.abort(), 1500);

      try {
        const res = await fetch(`${baseUrl}/`, {
          method: "GET",
          signal: controller.signal,
        });
        clearTimeout(timeoutId);

        if (!res.ok) return false;
        const data = await res.json().catch(() => null);
        if (data && data.device === "NavAI-ESP32") {
          this.disconnect();
          this.saveConfig({
            mode: "http-get",
            endpoint: `${baseUrl}/move`,
            sendRateHz: 15,
          });
          this.setStatus("connected", "ESP32 Connected");
          this.onLog("tx", `Auto-detected NavAI-ESP32 at ${baseUrl}/move`);
          return true;
        }
      } catch (_) {
        clearTimeout(timeoutId);
      }
      return false;
    }

    disconnect() {
      if (this.ws) {
        const old = this.ws;
        this.ws = null;
        try {
          old.close();
        } catch (_) {}
      }
    }

    setStatus(state, label) {
      this.status = state;
      this.onStatus(state, label);
    }

    /**
     * Send a rover drive command payload.
     * @param {Object} payload
     * @param {boolean} forceImmediate Bypass rate limit (used for STOP / E-STOP)
     */
    send(payload, forceImmediate = false) {
      const now = performance.now();
      const intervalMs = 1000 / Math.max(5, Math.min(50, Number(this.config.sendRateHz) || 20));
      const packetKey = `${payload.cmd}:${payload.left}:${payload.right}:${payload.estop ? 1 : 0}`;

      // Avoid spamming duplicate STOP frames when idle
      if (!forceImmediate) {
        if (payload.cmd === "STOP" && this.lastPacketKey === packetKey) {
          return;
        }
        if (now - this.lastSendTime < intervalMs) {
          return;
        }
      }

      this.lastSendTime = now;
      this.lastPacketKey = packetKey;

      const { mode, endpoint } = this.config;

      if (mode === "sim") {
        const tag = payload.estop ? "err" : "sim";
        this.onLog(
          tag,
          `${payload.estop ? "E-STOP" : "SIM"} → cmd=${payload.cmd} L=${payload.left}% R=${payload.right}% (x:${payload.x}, y:${payload.y})`
        );
        return;
      }

      if (mode === "ws") {
        if (!this.ws || this.ws.readyState !== WebSocket.OPEN) {
          if (forceImmediate) {
            this.onLog("warn", "WS offline — STOP packet queued/dropped.");
          }
          return;
        }
        const json = JSON.stringify(payload);
        try {
          this.ws.send(json);
          this.onLog(payload.estop ? "err" : "tx", `WS → ${json}`);
        } catch (err) {
          this.onLog("err", `WS send failed: ${err.message}`);
        }
        return;
      }

      if (mode === "http-post") {
        if (this.httpInFlight && !forceImmediate) return;
        this.httpInFlight = true;

        const controller = new AbortController();
        const timeoutId = setTimeout(() => controller.abort(), 1500);

        fetch(endpoint, {
          method: "POST",
          cache: "no-store",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(payload),
          signal: controller.signal,
        })
          .then(async (res) => {
            clearTimeout(timeoutId);
            if (!res.ok) throw new Error(`HTTP ${res.status}`);
            const reply = await res.json().catch(() => null);
            this.setStatus("connected", "HTTP POST OK");
            const pwmInfo = reply ? ` [ESP32 L=${reply.leftPwm} R=${reply.rightPwm}]` : "";
            this.onLog(
              payload.estop ? "err" : "tx",
              `POST → cmd=${payload.cmd} L=${payload.left}% R=${payload.right}%${pwmInfo}`
            );
          })
          .catch((err) => {
            clearTimeout(timeoutId);
            this.setStatus("error", "HTTP Error");
            this.onLog("err", `POST failed: ${err.message}`);
          })
          .finally(() => {
            this.httpInFlight = false;
          });
        return;
      }

      if (mode === "http-get") {
        if (this.httpInFlight && !forceImmediate) return;
        this.httpInFlight = true;

        let targetUrl = endpoint;
        try {
          const u = new URL(endpoint);
          u.searchParams.set("dir", payload.cmd.toLowerCase());
          u.searchParams.set("speed", String(payload.speed));
          u.searchParams.set("left", String(payload.left));
          u.searchParams.set("right", String(payload.right));
          u.searchParams.set("x", String(payload.x));
          u.searchParams.set("y", String(payload.y));
          if (payload.estop) u.searchParams.set("estop", "1");
          targetUrl = u.toString();
        } catch (_) {
          // Keep raw endpoint if URL construction fails
        }

        const controller = new AbortController();
        const timeoutId = setTimeout(() => controller.abort(), 1500);

        fetch(targetUrl, {
          method: "GET",
          cache: "no-store",
          signal: controller.signal,
        })
          .then(async (res) => {
            clearTimeout(timeoutId);
            if (!res.ok) throw new Error(`HTTP ${res.status}`);
            const reply = await res.json().catch(() => null);
            this.setStatus("connected", "ESP32 Connected");
            const pwmInfo = reply && reply.leftPwm !== undefined
              ? ` [ESP32 L=${reply.leftPwm} R=${reply.rightPwm}]`
              : "";
            this.onLog(
              payload.estop ? "err" : "tx",
              `GET → ${payload.cmd} L=${payload.left}% R=${payload.right}%${pwmInfo}`
            );
          })
          .catch((err) => {
            clearTimeout(timeoutId);
            this.setStatus("error", "HTTP Error");
            this.onLog("err", `GET failed: ${err.message}`);
          })
          .finally(() => {
            this.httpInFlight = false;
          });
      }
    }
  }

  global.NavAI = global.NavAI || {};
  global.NavAI.MotorTransport = MotorTransport;
})(window);
