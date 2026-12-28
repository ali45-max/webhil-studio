// ============================================================================
// WebHIL Studio - Direct Chrome/Edge WebSerial Bridge (STM32 / ESP32 / Arduino)
// Supports both simple throttle/steer frames AND Ali's bare-metal STM32F407
// SharedHostMailbox protocol ($HIL tx -> $VCU rx @ 921600 baud, heartbeat WDG).
// ============================================================================

export class WebSerialBridge {
    constructor() {
        this.port = null;
        this.reader = null;
        this.writer = null;
        this.connected = false;
        this.baudRate = 921600;
        this.lastRxText = "Waiting for USB device...";
        this.externalCmd = { throttle: 0, steer: 0, hasVcu: false, dac: 0, steerCur: 0, brakeCur: 4000, enc: 0, estop: 0 };
        this.packetsRx = 0;
        this.packetsTx = 0;
        this.heartbeat = 0;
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
        try { if (this.writer) await this.writer.releaseLock(); } catch {}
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

                    if (t.startsWith("$VCU,")) {
                        // Raw STM32 SharedHostMailbox stream: $VCU,dac,steer_cur,brake_cur,enc,estop
                        const p = t.slice(5).split(",");
                        if (p.length >= 5) {
                            const dac = parseInt(p[0], 10);
                            const steerCur = parseInt(p[1], 10);
                            const brakeCur = parseInt(p[2], 10);
                            const enc = parseInt(p[3], 10);
                            const estop = parseInt(p[4], 10);
                            if (!Number.isNaN(dac) && !Number.isNaN(steerCur)) {
                                this.externalCmd.hasVcu = true;
                                this.externalCmd.dac = dac;
                                this.externalCmd.steerCur = steerCur;
                                this.externalCmd.brakeCur = Number.isNaN(brakeCur) ? 4000 : brakeCur;
                                this.externalCmd.enc = Number.isNaN(enc) ? 0 : enc;
                                this.externalCmd.estop = Number.isNaN(estop) ? 0 : estop;
                                this.externalCmd.steer = Math.max(-0.59, Math.min(0.59, (steerCur / 6400) * 0.5934));
                                this.externalCmd.throttle = estop ? -1.0 : (dac >= 23200 ? (dac - 23200) / 32800 : 0);
                                this.packetsRx++;
                            }
                        }
                    } else if (t.startsWith("{")) {
                        try {
                            const j = JSON.parse(t);
                            if (typeof j.throttle === "number") this.externalCmd.throttle = j.throttle;
                            if (typeof j.steer === "number") this.externalCmd.steer = j.steer;
                            if (typeof j.dac === "number") {
                                this.externalCmd.hasVcu = true;
                                this.externalCmd.dac = j.dac;
                            }
                            if (typeof j.steer_cur === "number") this.externalCmd.steerCur = j.steer_cur;
                            if (typeof j.brake_cur === "number") this.externalCmd.brakeCur = j.brake_cur;
                            if (typeof j.enc === "number") this.externalCmd.enc = j.enc;
                            if (typeof j.estop === "number") this.externalCmd.estop = j.estop;
                            this.packetsRx++;
                        } catch {}
                    } else {
                        const parts = t.split(",");
                        if (parts.length >= 2) {
                            const th = parseFloat(parts[0]), st = parseFloat(parts[1]);
                            if (!Number.isNaN(th) && !Number.isNaN(st)) {
                                this.externalCmd.hasVcu = false;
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
        this.heartbeat = (this.heartbeat + 1) >>> 0;
        let fMin = 28, lMin = 28, rMin = 28;
        for (let i = 0; i < 72; i++) {
            const d = world.lidarRays[i];
            if (i <= 6 || i >= 66) fMin = Math.min(fMin, d);
            else if (i >= 10 && i <= 26) rMin = Math.min(rMin, d);
            else if (i >= 46 && i <= 62) lMin = Math.min(lMin, d);
        }
        const vcu = world.vcuState || {};
        const cmd = vcu.cmd || "N";
        const rpm = vcu.rpmStep || 1;
        const stCmd = vcu.steerTargetSteps || 0;
        const sig = vcu.signals || 0;
        const msg = `$HIL,${world.car.v.toFixed(2)},${fMin.toFixed(2)},${lMin.toFixed(2)},${rMin.toFixed(2)},${world.ekf.x.toFixed(2)},${world.ekf.z.toFixed(2)},${this.heartbeat},${cmd},${rpm},${stCmd},${sig}\n`;
        try {
            await this.writer.write(new TextEncoder().encode(msg));
            this.packetsTx++;
        } catch {}
    }
}
