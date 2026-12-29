// ============================================================================
// WebHIL Studio - Direct Chrome/Edge WebSerial Bridge (STM32F407 / ESP32 / Arduino)
// Supports both simple throttle/steer CSV/JSON frames AND full bidirectional
// STM32F407 USB-CDC / UART VCU frames ($HIL tx -> $VCU rx @ 921600 baud).
// ============================================================================

export class WebSerialBridge {
    constructor() {
        this.port = null;
        this.reader = null;
        this.writer = null;
        this.connected = false;
        this.baudRate = 921600;
        this.lastRxText = "Waiting for USB device...";
        this.externalCmd = {
            throttle: 0,
            steer: 0,
            hasVcu: false,
            dac: 0,
            steerCur: 0,
            brakeCur: 4000,
            enc: 0,
            estop: 0,
            dir: 0,
            lastRxMs: 0
        };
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
        // Assert DTR/RTS so bare-metal STM32 USB_OTG_FS CDC (g_dtr) begins streaming immediately
        try {
            await this.port.setSignals({ dataTerminalReady: true, requestToSend: true });
        } catch {}
        this.connected = true;
        this.externalCmd.lastRxMs = 0;
        this.packetsRx = 0;
        this.packetsTx = 0;
        this.writer = this.port.writable.getWriter();
        this.readLoop();
        return true;
    }

    async disconnect() {
        this.connected = false;
        this.externalCmd = {
            throttle: 0, steer: 0, hasVcu: false, dac: 0, steerCur: 0,
            brakeCur: 4000, enc: 0, estop: 0, dir: 0, lastRxMs: 0
        };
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
                        // STM32 VCU stream: $VCU,dac,steer_cur,brake_cur,enc,estop[,dir]
                        const p = t.slice(5).split(",");
                        if (p.length >= 5) {
                            const dac = parseInt(p[0], 10);
                            const steerCur = parseInt(p[1], 10);
                            const brakeCur = parseInt(p[2], 10);
                            const enc = parseInt(p[3], 10);
                            const estop = parseInt(p[4], 10);
                            const dir = p.length >= 6 ? (parseInt(p[5], 10) || 0) : 0;
                            if (!Number.isNaN(dac) && !Number.isNaN(steerCur)) {
                                this.externalCmd.hasVcu = true;
                                this.externalCmd.dac = dac;
                                this.externalCmd.steerCur = steerCur;
                                this.externalCmd.brakeCur = Number.isNaN(brakeCur) ? 4000 : brakeCur;
                                this.externalCmd.enc = Number.isNaN(enc) ? 0 : enc;
                                this.externalCmd.estop = Number.isNaN(estop) ? 0 : estop;
                                this.externalCmd.dir = dir ? 1 : 0;
                                this.externalCmd.steer = Math.max(-0.5934, Math.min(0.5934, (steerCur / 6400) * 0.5934));
                                const norm = dac >= 23200 ? Math.min(1, (dac - 23200) / 32800) : 0;
                                this.externalCmd.throttle = estop ? -1.0 : (dir ? -norm : norm);
                                this.externalCmd.lastRxMs = performance.now();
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
                            if (typeof j.dir === "number") this.externalCmd.dir = j.dir ? 1 : 0;
                            this.externalCmd.lastRxMs = performance.now();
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
                                this.externalCmd.lastRxMs = performance.now();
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
        const alphaDeg = world.routeAlphaDeg || 0;
        const distGoal = world.routeDistGoal || 0;
        const vcu = world.vcuState || {};
        const cmd = vcu.cmd || "N";
        const rpm = vcu.rpmStep || 1;
        const stCmd = vcu.steerTargetSteps || 0;
        const sig = vcu.signals || 0;
        const estop = world.hwEstop ? 1 : 0;
        const msg = `$HIL,${world.car.v.toFixed(2)},${fMin.toFixed(2)},${lMin.toFixed(2)},${rMin.toFixed(2)},${alphaDeg.toFixed(1)},${distGoal.toFixed(1)},${this.heartbeat},${cmd},${rpm},${stCmd},${sig},${estop}\n`;
        try {
            await this.writer.write(new TextEncoder().encode(msg));
            this.packetsTx++;
        } catch {}
    }
}
