(function (global) {
  "use strict";

  const TAB_META = {
    joystick: {
      title: "Joystick Control",
      subtitle: "Real-time manual drive interface for rover motor testing",
    },
    navigation: {
      title: "Navigation",
      subtitle: "Autonomous waypoint planning — awaiting sensor hardware",
    },
    mapping: {
      title: "Mapping",
      subtitle: "Real-time 2D SLAM & environment map — awaiting sensor hardware",
    },
    explanation: {
      title: "AI Explanation",
      subtitle: "Explainable AI (XAI) decision insights — awaiting AI pipeline",
    },
    admin: {
      title: "Admin Dashboard",
      subtitle: "System diagnostics & rover settings — module coming soon",
    },
  };

  document.addEventListener("DOMContentLoaded", () => {
    const { MotorTransport, VirtualJoystick } = global.NavAI;

    // --- DOM Elements ---
    const sidebar = document.querySelector(".sidebar");
    const sidebarBackdrop = document.getElementById("sidebarBackdrop");
    const mobileMenuBtn = document.getElementById("mobileMenuBtn");
    const navTabs = Array.from(document.querySelectorAll(".nav-tab"));
    const tabPanels = Array.from(document.querySelectorAll(".tab-panel"));
    const pageTitle = document.getElementById("pageTitle");
    const pageSubtitle = document.getElementById("pageSubtitle");

    const connStatusDot = document.getElementById("connStatusDot");
    const connStatusLabel = document.getElementById("connStatusLabel");
    const txRateBadge = document.getElementById("txRateBadge");

    const directionChip = document.getElementById("directionChip");
    const maxSpeedSlider = document.getElementById("maxSpeedSlider");
    const maxSpeedValue = document.getElementById("maxSpeedValue");
    const estopBtn = document.getElementById("estopBtn");

    const leftMotorVal = document.getElementById("leftMotorVal");
    const rightMotorVal = document.getElementById("rightMotorVal");
    const leftMotorBar = document.getElementById("leftMotorBar");
    const rightMotorBar = document.getElementById("rightMotorBar");

    const statY = document.getElementById("statY");
    const statX = document.getElementById("statX");
    const statAngle = document.getElementById("statAngle");
    const statPwm = document.getElementById("statPwm");

    const wheelLeft = document.getElementById("wheelLeft");
    const wheelRight = document.getElementById("wheelRight");
    const roverFrontLed = document.getElementById("roverFrontLed");
    const roverHeadingArrow = document.getElementById("roverHeadingArrow");

    const consoleLog = document.getElementById("consoleLog");
    const clearLogBtn = document.getElementById("clearLogBtn");

    // Modal elements
    const connectionModal = document.getElementById("connectionModal");
    const openConnectionBtn = document.getElementById("openConnectionBtn");
    const closeConnectionBtn = document.getElementById("closeConnectionBtn");
    const cancelConnectionBtn = document.getElementById("cancelConnectionBtn");
    const connectionForm = document.getElementById("connectionForm");
    const connModeSelect = document.getElementById("connModeSelect");
    const endpointGroup = document.getElementById("endpointGroup");
    const endpointInput = document.getElementById("endpointInput");
    const endpointHint = document.getElementById("endpointHint");
    const sendRateInput = document.getElementById("sendRateInput");
    const payloadPreviewCode = document.getElementById("payloadPreviewCode");

    let activeTab = "joystick";

    // --- Console Logger ---
    function appendLog(type, message) {
      const now = new Date();
      const ts = now.toTimeString().slice(0, 8);
      const row = document.createElement("div");
      row.className = "log-entry";

      const tagLabel =
        type === "tx" ? "TX" : type === "err" ? "ERR" : type === "warn" ? "WARN" : "SYS";

      row.innerHTML = `<span class="log-time">[${ts}]</span><span class="log-tag ${type}">${tagLabel}</span><span></span>`;
      row.lastElementChild.textContent = message;
      consoleLog.appendChild(row);

      // Keep console lightweight (max 80 entries)
      while (consoleLog.children.length > 80) {
        consoleLog.removeChild(consoleLog.firstElementChild);
      }
      consoleLog.scrollTop = consoleLog.scrollHeight;
    }

    clearLogBtn.addEventListener("click", () => {
      consoleLog.innerHTML = "";
      appendLog("sim", "Command stream cleared.");
    });

    // --- Transport Layer ---
    const transport = new MotorTransport({
      onStatus: (state, label) => {
        connStatusDot.className = `status-dot ${state}`;
        connStatusLabel.textContent = label;
      },
      onLog: appendLog,
    });

    function syncRateBadge() {
      const cfg = transport.getConfig();
      txRateBadge.textContent = `${cfg.sendRateHz} Hz`;
    }

    // --- Motor Visuals Updater ---
    function updateMotorBar(barEl, valEl, pct) {
      valEl.textContent = `${pct > 0 ? "+" : ""}${pct}%`;
      const widthPct = Math.abs(pct) / 2; // 0..50% from center
      if (pct > 0) {
        barEl.style.left = "50%";
        barEl.style.width = `${widthPct}%`;
        barEl.style.background = "var(--emerald)";
      } else if (pct < 0) {
        barEl.style.left = `${50 - widthPct}%`;
        barEl.style.width = `${widthPct}%`;
        barEl.style.background = "var(--amber)";
      } else {
        barEl.style.left = "50%";
        barEl.style.width = "0%";
      }
    }

    function updateWheelVisual(el, pct) {
      el.classList.remove("fwd", "rev");
      if (Math.abs(pct) < 3) return;
      el.classList.add(pct > 0 ? "fwd" : "rev");
      // Higher speed -> shorter animation duration (0.18s .. 0.9s)
      const dur = Math.max(0.18, 0.95 - (Math.abs(pct) / 100) * 0.77);
      el.style.setProperty("--tread-speed", `${dur.toFixed(2)}s`);
    }

    function renderTelemetry(data, isEstop = false) {
      directionChip.textContent = isEstop ? "E-STOPPED" : data.cmd.replace("_", " ");
      directionChip.classList.toggle("active", !isEstop && data.cmd !== "STOP");
      directionChip.classList.toggle("estop", isEstop);

      updateMotorBar(leftMotorBar, leftMotorVal, data.left);
      updateMotorBar(rightMotorBar, rightMotorVal, data.right);

      updateWheelVisual(wheelLeft, data.left);
      updateWheelVisual(wheelRight, data.right);

      const moving = data.cmd !== "STOP";
      roverFrontLed.classList.toggle("active", moving);
      roverHeadingArrow.classList.toggle("active", moving);
      roverHeadingArrow.style.transform = moving ? `rotate(${data.angle}deg)` : "rotate(0deg)";

      statY.textContent = data.y.toFixed(2);
      statX.textContent = data.x.toFixed(2);
      statAngle.textContent = `${data.angle}°`;
      statPwm.textContent = String(data.maxPwm);
    }

    // --- Virtual Joystick ---
    const joystick = new VirtualJoystick({
      arenaEl: document.getElementById("joystickArena"),
      knobEl: document.getElementById("joystickKnob"),
      vectorLineEl: document.getElementById("vectorLine"),
      onChange: (data, forceImmediate) => {
        renderTelemetry(data, false);
        transport.send(
          {
            type: "drive",
            cmd: data.cmd,
            x: data.x,
            y: data.y,
            left: data.left,
            right: data.right,
            leftPwm: data.leftPwm,
            rightPwm: data.rightPwm,
            speed: data.speed,
            estop: false,
          },
          forceImmediate
        );
      },
    });

    // Keep-alive heartbeat while driving so ESP32 failsafe watchdog stays fed
    setInterval(() => {
      if (activeTab !== "joystick") return;
      const data = joystick.computeTelemetry();
      if (data.cmd === "STOP") return;
      transport.send(
        {
          type: "drive",
          cmd: data.cmd,
          x: data.x,
          y: data.y,
          left: data.left,
          right: data.right,
          leftPwm: data.leftPwm,
          rightPwm: data.rightPwm,
          speed: data.speed,
          estop: false,
        },
        false
      );
    }, 300);

    // --- Max Speed Slider ---
    maxSpeedSlider.addEventListener("input", () => {
      const val = Number(maxSpeedSlider.value);
      maxSpeedValue.textContent = `${val}%`;
      joystick.setMaxSpeed(val);
    });

    // --- Emergency Stop ---
    function triggerEstop() {
      pressedKeys.clear();
      joystick.reset(false);
      const stopData = joystick.computeTelemetry();
      renderTelemetry(stopData, true);

      transport.send(
        {
          type: "drive",
          cmd: "STOP",
          x: 0,
          y: 0,
          left: 0,
          right: 0,
          leftPwm: 0,
          rightPwm: 0,
          speed: 0,
          estop: true,
        },
        true
      );

      estopBtn.classList.add("triggered");
      setTimeout(() => estopBtn.classList.remove("triggered"), 220);
    }

    estopBtn.addEventListener("click", triggerEstop);

    // --- Quick Directional Pad ---
    const dpadVectors = {
      forward: [0, 1],
      backward: [0, -1],
      left: [-1, 0],
      right: [1, 0],
    };

    document.querySelectorAll(".dpad-btn").forEach((btn) => {
      const dir = btn.dataset.dir;
      const vec = dpadVectors[dir];
      if (!vec) return;

      const press = (e) => {
        e.preventDefault();
        btn.classList.add("pressed");
        joystick.setVector(vec[0], vec[1], true);
      };

      const release = () => {
        if (!btn.classList.contains("pressed")) return;
        btn.classList.remove("pressed");
        joystick.reset(true);
      };

      btn.addEventListener("pointerdown", press);
      btn.addEventListener("pointerup", release);
      btn.addEventListener("pointerleave", release);
      btn.addEventListener("pointercancel", release);
    });

    // --- Keyboard Controls (WASD / Arrows / Spacebar E-STOP) ---
    const pressedKeys = new Set();

    function isInputFocused() {
      const el = document.activeElement;
      return (
        el &&
        (el.tagName === "INPUT" ||
          el.tagName === "SELECT" ||
          el.tagName === "TEXTAREA" ||
          !connectionModal.hidden)
      );
    }

    function applyKeyboardVector() {
      if (activeTab !== "joystick") return;
      let kx = 0;
      let ky = 0;
      if (pressedKeys.has("w") || pressedKeys.has("arrowup")) ky += 1;
      if (pressedKeys.has("s") || pressedKeys.has("arrowdown")) ky -= 1;
      if (pressedKeys.has("d") || pressedKeys.has("arrowright")) kx += 1;
      if (pressedKeys.has("a") || pressedKeys.has("arrowleft")) kx -= 1;

      const isStop = kx === 0 && ky === 0;
      joystick.setVector(kx, ky, isStop);
    }

    window.addEventListener("keydown", (e) => {
      if (isInputFocused()) return;
      const key = e.key.toLowerCase();

      if (key === " ") {
        e.preventDefault();
        triggerEstop();
        return;
      }

      if (["w", "a", "s", "d", "arrowup", "arrowdown", "arrowleft", "arrowright"].includes(key)) {
        if (activeTab !== "joystick") return;
        e.preventDefault();
        if (!pressedKeys.has(key)) {
          pressedKeys.add(key);
          applyKeyboardVector();
        }
      }
    });

    window.addEventListener("keyup", (e) => {
      const key = e.key.toLowerCase();
      if (pressedKeys.has(key)) {
        pressedKeys.delete(key);
        applyKeyboardVector();
      }
    });

    // Safety auto-stop if user switches tabs or minimizes window
    window.addEventListener("blur", () => {
      if (pressedKeys.size > 0 || joystick.x !== 0 || joystick.y !== 0) {
        pressedKeys.clear();
        joystick.reset(true);
      }
    });

    document.addEventListener("visibilitychange", () => {
      if (document.hidden) {
        pressedKeys.clear();
        joystick.reset(true);
      }
    });

    // --- Tab Switching ---
    function closeMobileMenu() {
      sidebar.classList.remove("open");
      sidebarBackdrop.hidden = true;
    }

    function switchTab(tabId) {
      if (activeTab === "joystick" && tabId !== "joystick") {
        // Safety stop motors when leaving joystick tab
        pressedKeys.clear();
        joystick.reset(true);
      }

      activeTab = tabId;
      navTabs.forEach((tab) => {
        const isTarget = tab.dataset.tab === tabId;
        tab.classList.toggle("active", isTarget);
        tab.setAttribute("aria-selected", String(isTarget));
      });

      tabPanels.forEach((panel) => {
        const isTarget = panel.id === `panel-${tabId}`;
        panel.classList.toggle("active", isTarget);
        panel.hidden = !isTarget;
      });

      const meta = TAB_META[tabId] || TAB_META.joystick;
      pageTitle.textContent = meta.title;
      pageSubtitle.textContent = meta.subtitle;

      closeMobileMenu();
    }

    navTabs.forEach((tab) => {
      tab.addEventListener("click", () => switchTab(tab.dataset.tab));
    });

    mobileMenuBtn.addEventListener("click", () => {
      const opening = !sidebar.classList.contains("open");
      sidebar.classList.toggle("open", opening);
      sidebarBackdrop.hidden = !opening;
    });

    sidebarBackdrop.addEventListener("click", closeMobileMenu);

    // --- Connection Modal ---
    function updateModalFieldsForMode(mode) {
      const isSim = mode === "sim";
      endpointGroup.style.display = isSim ? "none" : "flex";

      if (mode === "ws") {
        endpointInput.placeholder = "ws://192.168.4.1/ws";
        endpointHint.textContent = "WebSocket endpoint on your ESP32 or Raspberry Pi server.";
        payloadPreviewCode.textContent =
          '{ "type": "drive", "cmd": "FORWARD", "x": 0, "y": 0.85, "left": 64, "right": 64, "leftPwm": 163, "rightPwm": 163, "speed": 75, "estop": false }';
      } else if (mode === "http-post") {
        endpointInput.placeholder = "http://192.168.4.1/move";
        endpointHint.textContent = "POSTs JSON body directly to your car HTTP endpoint.";
        payloadPreviewCode.textContent =
          'POST /move  →  { "cmd": "FORWARD", "left": 64, "right": 64, "leftPwm": 163, "rightPwm": 163, "speed": 75 }';
      } else if (mode === "http-get") {
        endpointInput.placeholder = "http://192.168.4.1/move";
        endpointHint.textContent = "Sends query parameters like ?dir=forward&speed=75&left=64&right=64.";
        payloadPreviewCode.textContent =
          "GET /move?dir=forward&speed=75&left=64&right=64&x=0&y=0.85";
      } else {
        payloadPreviewCode.textContent =
          "Simulation Mode — commands are printed to the Motor Command Stream without network calls.";
      }
    }

    function openConnectionModal() {
      const cfg = transport.getConfig();
      connModeSelect.value = cfg.mode;
      endpointInput.value = cfg.endpoint;
      sendRateInput.value = cfg.sendRateHz;
      updateModalFieldsForMode(cfg.mode);
      connectionModal.hidden = false;
    }

    function closeConnectionModal() {
      connectionModal.hidden = true;
    }

    openConnectionBtn.addEventListener("click", openConnectionModal);
    closeConnectionBtn.addEventListener("click", closeConnectionModal);
    cancelConnectionBtn.addEventListener("click", closeConnectionModal);
    connectionModal.addEventListener("click", (e) => {
      if (e.target === connectionModal) closeConnectionModal();
    });

    connModeSelect.addEventListener("change", () => {
      const mode = connModeSelect.value;
      if (mode === "ws") {
        endpointInput.value = endpointInput.value
          .replace(/^http/i, "ws")
          .replace(/\/move$/i, "/ws");
      } else if (mode === "http-post" || mode === "http-get") {
        endpointInput.value = endpointInput.value
          .replace(/^ws/i, "http")
          .replace(/\/ws$/i, "/move");
      }
      updateModalFieldsForMode(mode);
    });

    connectionForm.addEventListener("submit", (e) => {
      e.preventDefault();
      transport.saveConfig({
        mode: connModeSelect.value,
        endpoint: endpointInput.value.trim(),
        sendRateHz: Math.max(5, Math.min(50, Number(sendRateInput.value) || 20)),
      });
      syncRateBadge();
      transport.connect();
      closeConnectionModal();
    });

    // --- Initial Boot ---
    syncRateBadge();
    renderTelemetry(joystick.computeTelemetry(), false);
    transport.connect();

    // Auto-connect if laptop/phone is already connected to NavAI-Rover Wi-Fi
    transport.autoDetectEsp32("http://192.168.4.1").then((found) => {
      if (found) syncRateBadge();
    });
  });
})(window);
