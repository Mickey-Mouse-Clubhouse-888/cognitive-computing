(function (global) {
  "use strict";

  function clamp(val, min, max) {
    return Math.max(min, Math.min(max, val));
  }

  class VirtualJoystick {
    constructor({ arenaEl, knobEl, vectorLineEl, deadzone = 0.08, onChange }) {
      this.arenaEl = arenaEl;
      this.knobEl = knobEl;
      this.vectorLineEl = vectorLineEl;
      this.deadzone = deadzone;
      this.onChange = onChange || function () {};

      this.activePointerId = null;
      this.maxSpeedPercent = 75;
      this.x = 0;
      this.y = 0;

      this.bindEvents();
    }

    setMaxSpeed(percent) {
      this.maxSpeedPercent = clamp(Number(percent) || 75, 10, 100);
      this.emitState(false);
    }

    bindEvents() {
      this.arenaEl.addEventListener("pointerdown", (e) => {
        if (this.activePointerId !== null) return;
        e.preventDefault();
        this.activePointerId = e.pointerId;
        this.arenaEl.setPointerCapture(e.pointerId);
        this.arenaEl.classList.add("dragging");
        this.updateFromPointer(e);
      });

      this.arenaEl.addEventListener("pointermove", (e) => {
        if (e.pointerId !== this.activePointerId) return;
        e.preventDefault();
        this.updateFromPointer(e);
      });

      const release = (e) => {
        if (e.pointerId !== this.activePointerId) return;
        this.activePointerId = null;
        this.arenaEl.classList.remove("dragging");
        this.reset(true);
      };

      this.arenaEl.addEventListener("pointerup", release);
      this.arenaEl.addEventListener("pointercancel", release);
    }

    getMaxRadius() {
      const arenaRect = this.arenaEl.getBoundingClientRect();
      const knobRect = this.knobEl.getBoundingClientRect();
      return Math.max(20, (arenaRect.width - knobRect.width) / 2 - 4);
    }

    updateFromPointer(e) {
      const rect = this.arenaEl.getBoundingClientRect();
      const cx = rect.left + rect.width / 2;
      const cy = rect.top + rect.height / 2;
      const maxR = this.getMaxRadius();

      let dx = e.clientX - cx;
      let dy = e.clientY - cy;
      const dist = Math.hypot(dx, dy);

      if (dist > maxR) {
        dx = (dx / dist) * maxR;
        dy = (dy / dist) * maxR;
      }

      const normX = dx / maxR;
      const normY = -dy / maxR; // Up is positive forward throttle
      this.applyVector(normX, normY, false);
    }

    /**
     * Programmatically set stick vector (used for keyboard WASD & quick D-pad).
     */
    setVector(normX, normY, forceImmediate = false) {
      const mag = Math.hypot(normX, normY);
      if (mag > 1) {
        normX /= mag;
        normY /= mag;
      }
      this.applyVector(normX, normY, forceImmediate);
    }

    reset(forceImmediate = true) {
      this.applyVector(0, 0, forceImmediate);
    }

    applyVector(rawX, rawY, forceImmediate) {
      const mag = Math.hypot(rawX, rawY);
      if (mag < this.deadzone) {
        this.x = 0;
        this.y = 0;
      } else {
        // Rescale smoothly from deadzone edge to 1.0
        const scaledMag = clamp((mag - this.deadzone) / (1 - this.deadzone), 0, 1);
        this.x = (rawX / mag) * scaledMag;
        this.y = (rawY / mag) * scaledMag;
      }

      this.renderKnob();
      this.emitState(forceImmediate);
    }

    renderKnob() {
      const maxR = this.getMaxRadius();
      const px = this.x * maxR;
      const py = -this.y * maxR;
      this.knobEl.style.transform = `translate3d(${px.toFixed(1)}px, ${py.toFixed(1)}px, 0)`;

      if (this.vectorLineEl) {
        // SVG viewBox is 280x280 with center (140, 140)
        const svgScale = 100;
        const x2 = 140 + this.x * svgScale;
        const y2 = 140 - this.y * svgScale;
        this.vectorLineEl.setAttribute("x2", x2.toFixed(1));
        this.vectorLineEl.setAttribute("y2", y2.toFixed(1));
      }
    }

    classifyCommand(x, y) {
      const mag = Math.hypot(x, y);
      if (mag < 0.05) return "STOP";

      // Angle in degrees where 0 = Forward (North), +90 = Right (East), -90 = Left (West)
      const deg = (Math.atan2(x, y) * 180) / Math.PI;
      if (deg >= -22.5 && deg < 22.5) return "FORWARD";
      if (deg >= 22.5 && deg < 67.5) return "FORWARD_RIGHT";
      if (deg >= 67.5 && deg < 112.5) return "RIGHT";
      if (deg >= 112.5 && deg < 157.5) return "BACKWARD_RIGHT";
      if (deg >= 157.5 || deg < -157.5) return "BACKWARD";
      if (deg >= -157.5 && deg < -112.5) return "BACKWARD_LEFT";
      if (deg >= -112.5 && deg < -67.5) return "LEFT";
      return "FORWARD_LEFT";
    }

    computeTelemetry() {
      const x = Number(this.x.toFixed(2));
      const y = Number(this.y.toFixed(2));
      const magnitude = clamp(Math.hypot(this.x, this.y), 0, 1);
      const angleDeg = magnitude < 0.05 ? 0 : Math.round((Math.atan2(this.x, this.y) * 180) / Math.PI);

      // Differential drive mixing (arcade drive)
      const rawLeft = clamp(this.y + this.x, -1, 1);
      const rawRight = clamp(this.y - this.x, -1, 1);

      const scale = this.maxSpeedPercent;
      const left = Math.round(rawLeft * scale);
      const right = Math.round(rawRight * scale);

      const leftPwm = Math.round((left / 100) * 255);
      const rightPwm = Math.round((right / 100) * 255);
      const maxPwm = Math.round((scale / 100) * 255);

      const cmd = this.classifyCommand(this.x, this.y);

      return {
        cmd,
        x,
        y,
        magnitude: Number(magnitude.toFixed(2)),
        angle: angleDeg,
        speed: scale,
        left,
        right,
        leftPwm,
        rightPwm,
        maxPwm,
      };
    }

    emitState(forceImmediate) {
      const data = this.computeTelemetry();
      this.onChange(data, forceImmediate);
    }
  }

  global.NavAI = global.NavAI || {};
  global.NavAI.VirtualJoystick = VirtualJoystick;
})(window);
