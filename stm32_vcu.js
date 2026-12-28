// ============================================================================
// WebHIL Studio - Authentic STM32F407VGTx VCU Register Twin & 5-State EKF
// Direct port of Ali Arpacı's bare-metal firmware/Src/main.cpp & ekf_navigation.py:
// - SharedHostMailbox (0x20010000): cmd, rpm_step (1..50), heartbeat watchdog
// - DAC1->DHR12L1 deadband jump (23200), slew limiter (+320 / -450 per 10ms)
// - Safe Direction Lockout (ramping DAC to 0 before toggling PA6 DIR_FORWARD/REV)
// - TIM4 50us Stepper Steering (±6400 steps) & Preloaded Brake Actuator (4000..4800)
// - TIM3 Quadrature Encoder (0.0185 m/tick) + TIM1 Input Capture Hall period
// - 5-State Extended Kalman Filter X = [x, z, yaw, v, yawRate]^T with F/P/Q/H/R/K
// ============================================================================

export const VCU_CONST = {
    DAC_ZERO: 0,
    DAC_DEADBAND_JUMP: 23200,
    DAC_MIN_RUN: 24000,
    DAC_MAX_CLAMP: 56000,
    DAC_SLEW_STEP: 320,
    DAC_DECEL_STEP: 450,
    WDG_TIMEOUT_TICKS: 300,
    STEER_LIMIT_STEPS: 6400,
    MAX_STEER_RAD: (34.0 * Math.PI) / 180.0,
    BRAKE_PRELOAD_STEPS: 4000,
    BRAKE_MAX_STEPS: 4800,
    METERS_PER_TICK: 0.0185,
    DIR_FORWARD: 0,
    DIR_REVERSE: 1
};

function wrapRad(a) {
    while (a > Math.PI) a -= 2 * Math.PI;
    while (a < -Math.PI) a += 2 * Math.PI;
    return a;
}

/**
 * Bare-metal STM32F407VGTx VCU actuator & register simulator (TIM2 10ms + TIM4 50us).
 */
export class STM32VCU {
    constructor() {
        this.reset();
    }

    reset() {
        this.cmd = "N";
        this.rpmStep = 1;
        this.targetDir = VCU_CONST.DIR_FORWARD;
        this.actualDir = VCU_CONST.DIR_FORWARD;
        this.targetDac = 0;
        this.currentDac = 0;
        this.lastHb = 0;
        this.wdgCounter = 0;
        this.estopActive = false;
        this.hwEstop = false;

        this.steerTargetSteps = 0;
        this.steerCurSteps = 0;
        this.brakeTargetSteps = VCU_CONST.BRAKE_PRELOAD_STEPS;
        this.brakeCurSteps = VCU_CONST.BRAKE_PRELOAD_STEPS;

        this.encoderAccumM = 0;
        this.encoderCount = 0;
        this.hallPeriodUs = 0;
        this.signals = 0; // bit0=Left, bit1=Right
        this.brakeLampOn = false;
        this._tick10msAccum = 0;
    }

    /**
     * Advances VCU TIM2 (10ms control tick) + TIM4 (50us stepper pulses) over simulation dt.
     */
    step(dt, { cmd, rpmStep, steerCmdSteps, heartbeat, signals, vReal }) {
        this.cmd = cmd;
        this.rpmStep = Math.max(1, Math.min(50, Math.round(rpmStep)));
        this.signals = signals | 0;
        this.steerTargetSteps = Math.max(
            -VCU_CONST.STEER_LIMIT_STEPS,
            Math.min(VCU_CONST.STEER_LIMIT_STEPS, Math.round(steerCmdSteps))
        );

        // TIM3 Quadrature Encoder & TIM1 Hall Period feedback from vehicle shaft
        this.encoderAccumM += vReal * dt;
        const deltaTicks = Math.trunc(this.encoderAccumM / VCU_CONST.METERS_PER_TICK);
        if (deltaTicks !== 0) {
            this.encoderCount += deltaTicks;
            this.encoderAccumM -= deltaTicks * VCU_CONST.METERS_PER_TICK;
        }
        const absV = Math.abs(vReal);
        this.hallPeriodUs = absV > 0.08 ? Math.min(650000, Math.round((0.18 / absV) * 1e6)) : 0;

        // Fast TIM4 stepper pursuit (~28,000 steps/sec effective ramp response)
        const maxSteerDelta = 28000 * dt;
        const sDiff = this.steerTargetSteps - this.steerCurSteps;
        if (Math.abs(sDiff) <= maxSteerDelta) this.steerCurSteps = this.steerTargetSteps;
        else this.steerCurSteps += Math.sign(sDiff) * maxSteerDelta;

        const maxBrakeDelta = 9500 * dt;
        const bDiff = this.brakeTargetSteps - this.brakeCurSteps;
        if (Math.abs(bDiff) <= maxBrakeDelta) this.brakeCurSteps = this.brakeTargetSteps;
        else this.brakeCurSteps += Math.sign(bDiff) * maxBrakeDelta;

        // Execute discrete 10ms TIM2_IRQHandler control ticks
        this._tick10msAccum += dt;
        while (this._tick10msAccum >= 0.01) {
            this._tick10msAccum -= 0.01;
            this._tim2Tick(heartbeat);
        }

        const dacNorm = this.currentDac >= VCU_CONST.DAC_DEADBAND_JUMP
            ? (this.currentDac - VCU_CONST.DAC_DEADBAND_JUMP) /
              (VCU_CONST.DAC_MAX_CLAMP - VCU_CONST.DAC_DEADBAND_JUMP)
            : 0;
        const dirSign = this.actualDir === VCU_CONST.DIR_REVERSE ? -1 : 1;
        const brakeSpan = VCU_CONST.BRAKE_MAX_STEPS - VCU_CONST.BRAKE_PRELOAD_STEPS;
        const brakeNorm = Math.max(
            0,
            Math.min(1, (this.brakeCurSteps - VCU_CONST.BRAKE_PRELOAD_STEPS) / Math.max(1, brakeSpan))
        );
        const steerRad = (this.steerCurSteps / VCU_CONST.STEER_LIMIT_STEPS) * VCU_CONST.MAX_STEER_RAD;

        return {
            driveFrac: this.estopActive ? 0 : dirSign * dacNorm,
            brakeNorm,
            steerRad,
            dac: this.currentDac,
            pa4Volts: (this.currentDac / 65535.0) * 3.0,
            steerCurSteps: Math.round(this.steerCurSteps),
            brakeCurSteps: Math.round(this.brakeCurSteps),
            encoderCount: this.encoderCount,
            hallPeriodUs: this.hallPeriodUs,
            estopActive: this.estopActive,
            brakeLampOn: this.brakeLampOn
        };
    }

    _tim2Tick(heartbeat) {
        if (heartbeat !== this.lastHb) {
            this.lastHb = heartbeat;
            this.wdgCounter = 0;
        } else {
            this.wdgCounter++;
        }

        const wdgExpired = this.wdgCounter > VCU_CONST.WDG_TIMEOUT_TICKS;
        const brakeCmd = this.cmd === "B" || this.cmd === "b";
        this.estopActive = this.hwEstop || wdgExpired;

        if (this.hwEstop || wdgExpired || brakeCmd) {
            this.targetDac = VCU_CONST.DAC_ZERO;
            this.currentDac = VCU_CONST.DAC_ZERO;
            this.brakeTargetSteps = VCU_CONST.BRAKE_MAX_STEPS;
            this.brakeLampOn = true;
            return;
        }

        this.brakeTargetSteps = VCU_CONST.BRAKE_PRELOAD_STEPS;

        const computedDac = VCU_CONST.DAC_MIN_RUN + Math.floor(
            ((this.rpmStep - 1) * (VCU_CONST.DAC_MAX_CLAMP - VCU_CONST.DAC_MIN_RUN)) / 49
        );

        if (this.cmd === "W" || this.cmd === "w") {
            this.targetDir = VCU_CONST.DIR_FORWARD;
            this.targetDac = computedDac;
        } else if (this.cmd === "S" || this.cmd === "s") {
            this.targetDir = VCU_CONST.DIR_REVERSE;
            this.targetDac = computedDac;
        } else {
            this.targetDac = VCU_CONST.DAC_ZERO;
        }

        // Hardware Direction-Change Safety Lockout: bring DAC to 0 before flipping PA6!
        if (this.targetDir !== this.actualDir) {
            if (this.currentDac > VCU_CONST.DAC_DEADBAND_JUMP) {
                this.currentDac -= VCU_CONST.DAC_DECEL_STEP;
                if (this.currentDac < VCU_CONST.DAC_DEADBAND_JUMP) this.currentDac = VCU_CONST.DAC_ZERO;
            } else {
                this.currentDac = VCU_CONST.DAC_ZERO;
                this.actualDir = this.targetDir;
            }
            this.brakeLampOn = true;
            return;
        }

        let decelerating = false;
        if (this.targetDac > this.currentDac) {
            if (this.currentDac < VCU_CONST.DAC_DEADBAND_JUMP) {
                this.currentDac = VCU_CONST.DAC_DEADBAND_JUMP;
            } else {
                const diff = this.targetDac - this.currentDac;
                this.currentDac += diff > VCU_CONST.DAC_SLEW_STEP ? VCU_CONST.DAC_SLEW_STEP : diff;
            }
        } else if (this.targetDac < this.currentDac) {
            decelerating = true;
            if (this.currentDac > VCU_CONST.DAC_DEADBAND_JUMP + VCU_CONST.DAC_DECEL_STEP) {
                this.currentDac -= VCU_CONST.DAC_DECEL_STEP;
            } else {
                this.currentDac = VCU_CONST.DAC_ZERO;
            }
        }
        this.brakeLampOn = decelerating && this.currentDac > 0;
    }
}

/**
 * 5-State Extended Kalman Filter from ekf_navigation.py:
 * X = [x, z, yaw_rad, v_ms, yaw_rate_rads]
 * Fuses STM32 TIM3 Encoder + 6-axis Gyro + optional GPS (drops gracefully under Jam GPS!).
 */
export class ExtendedKalmanFilter5 {
    constructor(x = 0, z = 0, yaw = 0) {
        this.reset(x, z, yaw);
    }

    reset(x, z, yaw) {
        this.X = new Float64Array([x, z, yaw, 0, 0]);
        // Row-major 5x5 covariance matrix P
        this.P = new Float64Array(25);
        this.P[0] = 0.2; this.P[6] = 0.2; this.P[12] = 0.05; this.P[18] = 0.5; this.P[24] = 0.05;
        this.Q = [0.04, 0.04, 0.008, 0.15, 0.01];
        this.lastEnc = null;
        this.sigma = 0.45;
        this.posErrorM = 0.0;
        this.gpsAvailable = true;
    }

    predict(dt) {
        if (dt <= 0) return;
        const x = this.X[0], z = this.X[1], th = this.X[2], v = this.X[3], w = this.X[4];
        this.X[0] = x + v * Math.cos(th) * dt;
        this.X[1] = z + v * Math.sin(th) * dt;
        this.X[2] = wrapRad(th + w * dt);

        // Jacobian F = I + dF*dt
        const F = new Float64Array(25);
        for (let i = 0; i < 5; i++) F[i * 5 + i] = 1.0;
        F[0 * 5 + 2] = -v * Math.sin(th) * dt;
        F[0 * 5 + 3] = Math.cos(th) * dt;
        F[1 * 5 + 2] = v * Math.cos(th) * dt;
        F[1 * 5 + 3] = Math.sin(th) * dt;
        F[2 * 5 + 4] = dt;

        // FP = F * P
        const FP = new Float64Array(25);
        for (let i = 0; i < 5; i++) {
            for (let j = 0; j < 5; j++) {
                let s = 0;
                for (let k = 0; k < 5; k++) s += F[i * 5 + k] * this.P[k * 5 + j];
                FP[i * 5 + j] = s;
            }
        }
        // P = FP * F^T + Q * dt
        for (let i = 0; i < 5; i++) {
            for (let j = 0; j < 5; j++) {
                let s = 0;
                for (let k = 0; k < 5; k++) s += FP[i * 5 + k] * F[j * 5 + k];
                this.P[i * 5 + j] = s + (i === j ? this.Q[i] * dt : 0);
            }
        }
    }

    _scalarUpdate(idx, zMeas, rVar, isAngle = false) {
        const y = isAngle ? wrapRad(zMeas - this.X[idx]) : (zMeas - this.X[idx]);
        const s = this.P[idx * 5 + idx] + rVar;
        if (s <= 1e-9) return;
        const K = new Float64Array(5);
        for (let i = 0; i < 5; i++) K[i] = this.P[i * 5 + idx] / s;
        for (let i = 0; i < 5; i++) this.X[i] += K[i] * y;
        if (isAngle) this.X[2] = wrapRad(this.X[2]);

        const rowIdx = new Float64Array(5);
        for (let j = 0; j < 5; j++) rowIdx[j] = this.P[idx * 5 + j];
        for (let i = 0; i < 5; i++) {
            for (let j = 0; j < 5; j++) {
                this.P[i * 5 + j] -= K[i] * rowIdx[j];
            }
        }
    }

    updateImuAndEncoder(dt, trueYawRate, encCount, noiseBoost = false) {
        if (dt <= 0) return;
        let measV = this.X[3];
        if (this.lastEnc !== null) {
            const dTicks = encCount - this.lastEnc;
            if (Math.abs(dTicks) < 5000) measV = (dTicks * VCU_CONST.METERS_PER_TICK) / dt;
        }
        this.lastEnc = encCount;
        const gyroNoise = (Math.random() - 0.5) * (noiseBoost ? 0.08 : 0.02);
        this._scalarUpdate(3, measV, 0.05, false);
        this._scalarUpdate(4, trueYawRate + gyroNoise, 0.015, false);
    }

    updateGps(trueX, trueZ, trueYaw, gpsAvailable) {
        this.gpsAvailable = gpsAvailable;
        if (gpsAvailable) {
            const nXY = (Math.random() - 0.5) * 0.45;
            const nZ = (Math.random() - 0.5) * 0.45;
            const nY = (Math.random() - 0.5) * 0.03;
            this._scalarUpdate(0, trueX + nXY, 0.35, false);
            this._scalarUpdate(1, trueZ + nZ, 0.35, false);
            this._scalarUpdate(2, trueYaw + nY, 0.03, true);
        }
        this.posErrorM = Math.hypot(this.X[0] - trueX, this.X[1] - trueZ);
        this.sigma = Math.min(6.5, Math.max(0.45, Math.sqrt(Math.max(0, this.P[0] + this.P[6])) * 1.45));
    }
}
