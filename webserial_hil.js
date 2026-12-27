// ============================================================================
// WebHIL Studio - Direct Chrome/Edge WebSerial Bridge (STM32 / ESP32 / Arduino)
// Zero OpenOCD, zero Python drivers: streams 360-deg LiDAR & EKF pose over USB
// and accepts hardware steering/throttle commands directly in the browser!
// ============================================================================

export class WebSerialBridge {
    constructor() {
        this.port = null;
        this.reader = null;
        this.writer = null;
        this.connected = false;
        this.baudRate = 921600;
        this.lastRxText = "Waiting for USB device...";
        this.externalCmd = { throttle: 0, steer: 0 };
        this.packetsRx = 0;
        this.packetsTx = 0;
    }

    isSupported() {
        return typeof navigator !== "undefined" && "serial" in navigator;
    }

    async connect(baudRate = 921600) {
        if (!this.isSupported()) {
            throw new Error("WebSerial requires Chrome/Edge on HTTPS or localhost.");
        }
        this.baudRate = baudRate;
        this.port = await navigator.serial.requestPort();
        await this.port.open({ baudRate });
        this.connected = true;
        this.writer = this.port.writable.getWriter();
        this.readLoop();
        return true;
    }

    async disconnect() {
        this.connected = false;
        try { if (this.reader) await this.reader.cancel(); } catch {}
        try { if (this.writer) this.writer.releaseLock(); } catch {}
        try { if (this.port) await this.port.close(); } catch {}
        this.port = null;
    }

    async readLoop() {
        const dec = new TextDecoder();
        let buf = "";
        try {
            this.reader = this.port.readable.getReader();
            while (this.connected) {
                const { value, done } = await this.reader.read();
                if (done) break;
                if (!value) continue;
                buf += dec.decode(value, { stream: true });
                const lines = buf.split("\n");
                buf = lines.pop() || "";
                for (const ln of lines) {
                    const t = ln.trim();
                    if (!t) continue;
                    this.lastRxText = t.slice(0, 64);
                    // Parse simple CSV/JSON from STM32/ESP32: e.g. "0.45,-0.22" or {"throttle":0.4,"steer":-0.2}
                    if (t.startsWith("{")) {
                        try {
                            const j = JSON.parse(t);
                            if (typeof j.throttle === "number") this.externalCmd.throttle = j.throttle;
                            if (typeof j.steer === "number") this.externalCmd.steer = j.steer;
                            this.packetsRx++;
                        } catch {}
                    } else {
                        const parts = t.split(",");
                        if (parts.length >= 2) {
                            const th = parseFloat(parts[0]), st = parseFloat(parts[1]);
                            if (!Number.isNaN(th) && !Number.isNaN(st)) {
                                this.externalCmd.throttle = th;
                                this.externalCmd.steer = st;
                                this.packetsRx++;
                            }
                        }
                    }
                }
            }
        } catch (err) {
            this.lastRxText = "Disconnected: " + err.message;
        } finally {
            this.connected = false;
        }
    }

    async sendTelemetry(world) {
        if (!this.connected || !this.writer) return;
        // Send compact frame compatible with STM32 / ESP32 UART parsers:
        // Front/Left/Right min LiDAR + speed + goal distance + yaw error
        let fMin = 26, lMin = 26, rMin = 26;
        for (let i = 0; i < 72; i++) {
            const d = world.lidarRays[i];
            if (i <= 6 || i >= 66) fMin = Math.min(fMin, d);
            else if (i >= 10 && i <= 26) rMin = Math.min(rMin, d);
            else if (i >= 46 && i <= 62) lMin = Math.min(lMin, d);
        }
        const msg = `$HIL,${world.car.v.toFixed(2)},${fMin.toFixed(2)},${lMin.toFixed(2)},${rMin.toFixed(2)},${world.ekf.x.toFixed(2)},${world.ekf.z.toFixed(2)}\n`;
        try {
            await this.writer.write(new TextEncoder().encode(msg));
            this.packetsTx++;
        } catch {}
    }
}
