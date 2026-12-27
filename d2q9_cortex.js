// ============================================================================
// WebHIL Studio - 16x16 D2Q9 Acoustic Wave / Phonon Reafference Modulator
// Upper-layer anomaly & adaptation cortex supervising Pure Pursuit + MPC:
// - Matched impedance (prediction == sensor) -> calm equilibrium (0 override)
// - Sensor-prediction mismatch (Flip Steer / Power drop / Stall) -> boundary
//   bounce-back injects phase-signed waves into 256 D2Q9 lattice cells;
//   net wall pressure modulates steerPolarity, throttleGain & lookaheadScale!
// ============================================================================

const W = 16;
const H = 16;
const N = W * H;

// Standard D2Q9 lattice vectors: [C, E, N, W, S, NE, NW, SW, SE]
const CX = new Int8Array([0, 1, 0, -1, 0, 1, -1, -1, 1]);
const CY = new Int8Array([0, 0, -1, 0, 1, -1, -1, 1, 1]);
const OPP = new Uint8Array([0, 3, 4, 1, 2, 7, 8, 5, 6]);
const WEIGHTS = new Float32Array([4 / 9, 1 / 9, 1 / 9, 1 / 9, 1 / 9, 1 / 36, 1 / 36, 1 / 36, 1 / 36]);

export class D2Q9Cortex {
    constructor() {
        this.f = new Float32Array(N * 9);
        this.fNext = new Float32Array(N * 9);
        this.rho = new Float32Array(N);      // Scalar wave pressure per cell (visualized in HUD)
        this.signField = new Float32Array(N); // Signed polarity wave [-1 .. +1]
        this.obstacle = new Uint8Array(N);   // Carved internal scatter crystal geometry

        this.reset();
    }

    reset() {
        this.f.fill(0);
        this.fNext.fill(0);
        this.rho.fill(0);
        this.signField.fill(0);
        this.obstacle.fill(0);

        // Carve 3 vertical acoustic waveguides in the 16x16 crystal:
        // Left (x=1..4: +1 normal polarity), Center (x=6..9: throttle deficit), Right (x=11..14: -1 inverted)
        for (let y = 3; y <= 11; y++) {
            this.obstacle[y * W + 5] = 1;
            this.obstacle[y * W + 10] = 1;
        }
        // Scatter prisms inside each channel at y = 7
        this.obstacle[7 * W + 2] = 1;
        this.obstacle[7 * W + 13] = 1;

        // Seed calm initial left-port baseline (+1 normal polarity equilibrium)
        for (let y = 2; y < 15; y++) {
            for (let x = 1; x < 5; x++) {
                this.signField[y * W + x] = 0.85;
                this.rho[y * W + x] = 0.45;
                for (let k = 0; k < 9; k++) {
                    this.f[(y * W + x) * 9 + k] = WEIGHTS[k] * 0.45;
                }
            }
        }

        this.steerPolarityCorr = 1.0;
        this.steerSign = 1.0;
        this.throttleGain = 1.0;
        this.lookaheadScale = 1.0;
        this.turbulence = 0.0;
        this.faultActivity = 0.0;
    }

    /**
     * Runs one D2Q9 Collision + Streaming + Impedance-Boundary cycle.
     * Inputs:
     *   - hasYawEvidence: true when speed & predSteer are large enough to observe steering plant sign
     *   - observedPlantSign: +1 (normal) or -1 (inverted wiring detected by yaw vs predSteer)
     *   - accelMismatch: positive when commanded throttle doesn't yield expected acceleration (Power -65%)
     *   - cornerStall: 0..1 pressure when blocked or sharply turning
     */
    step({ hasYawEvidence, observedPlantSign, accelMismatch, cornerStall }) {
        // 1. Impedance Boundary Injection (Reafference Mismatch -> Wave Excitation)
        if (hasYawEvidence) {
            const targetCols = observedPlantSign > 0 ? [1, 2, 3, 4] : [11, 12, 13, 14];
            const oppCols = observedPlantSign > 0 ? [11, 12, 13, 14] : [1, 2, 3, 4];
            const mismatchBurst = (observedPlantSign !== this.steerSign) ? 1.65 : 0.65;
            this.faultActivity = 0.90 * this.faultActivity + 0.10 * (observedPlantSign !== this.steerSign ? 1.0 : 0.0);

            for (const c of targetCols) {
                for (let dy = 1; dy <= 2; dy++) {
                    const idx = dy * W + c;
                    this.f[idx * 9 + 4] += 0.22 * mismatchBurst; // Downward South wave
                    this.f[idx * 9 + 8] += 0.10 * mismatchBurst;
                    this.f[idx * 9 + 7] += 0.10 * mismatchBurst;
                    this.signField[idx] = Math.max(-1, Math.min(1, this.signField[idx] * 0.70 + observedPlantSign * 0.30));
                }
            }
            for (const oc of oppCols) {
                for (let dy = 1; dy <= 14; dy++) {
                    const oIdx = dy * W + oc;
                    for (let k = 0; k < 9; k++) this.f[oIdx * 9 + k] *= 0.80; // Active inhibition of conflicting waveguide
                    this.signField[oIdx] *= 0.80;
                }
            }
        } else {
            this.faultActivity *= 0.985;
        }

        // Center power/throttle deficit excitation (middle channel x = 6..9)
        if (accelMismatch > 0.08) {
            const boostPump = Math.min(0.85, accelMismatch * 0.85);
            for (const cx of [7, 8]) {
                for (let dy = 1; dy <= 3; dy++) {
                    const idx = dy * W + cx;
                    this.f[idx * 9 + 4] += boostPump;
                    this.f[idx * 9 + 8] += boostPump * 0.25;
                    this.f[idx * 9 + 7] += boostPump * 0.25;
                }
            }
        }

        // 2. BGK Collision + Sign Transport
        const omega = 1.15;
        const damp = 0.92; // Crisp dissipative crystal prevents cross-channel leakage
        this.fNext.fill(0);

        for (let y = 0; y < H; y++) {
            for (let x = 0; x < W; x++) {
                const idx = y * W + x;
                if (this.obstacle[idx]) {
                    // Bounce-back crystal wall reflects waves cleanly
                    for (let k = 0; k < 9; k++) {
                        this.fNext[idx * 9 + OPP[k]] += this.f[idx * 9 + k] * 0.92;
                    }
                    this.rho[idx] = 0;
                    continue;
                }

                const base = idx * 9;
                let rhoSum = 0, ux = 0, uy = 0;
                for (let k = 0; k < 9; k++) {
                    const fk = this.f[base + k];
                    rhoSum += fk;
                    ux += CX[k] * fk;
                    uy += CY[k] * fk;
                }
                const invRho = rhoSum > 1e-5 ? 1.0 / rhoSum : 0.0;
                ux = Math.max(-0.35, Math.min(0.35, ux * invRho));
                uy = Math.max(-0.35, Math.min(0.35, uy * invRho));
                const uSq = ux * ux + uy * uy;

                for (let k = 0; k < 9; k++) {
                    const cu = CX[k] * ux + CY[k] * uy;
                    const feq = WEIGHTS[k] * rhoSum * (1.0 + 3.0 * cu + 4.5 * cu * cu - 1.5 * uSq);
                    const postCol = Math.max(0, (this.f[base + k] + omega * (feq - this.f[base + k])) * damp);

                    let nx = x + CX[k];
                    let ny = y + CY[k];
                    // Closed cavity bounce-back at outer walls (or slight matched absorption at top/bottom)
                    if (nx < 0 || nx >= W || ny < 0 || ny >= H) {
                        const absorb = (ny >= H || ny < 0) ? 0.55 : 0.85; // Impedance window exit absorption!
                        this.fNext[base + OPP[k]] += postCol * absorb;
                    } else {
                        const nIdx = ny * W + nx;
                        this.fNext[nIdx * 9 + k] += postCol;
                    }
                }
            }
        }

        // Swap lattices & compute scalar rho + advect signed polarity gently
        const tmp = this.f;
        this.f = this.fNext;
        this.fNext = tmp;

        let totalTurb = 0;
        let leftMotorFlux = 0;
        let rightMotorFlux = 0;
        let centerPowerFlux = 0;

        for (let y = 0; y < H; y++) {
            for (let x = 0; x < W; x++) {
                const idx = y * W + x;
                const base = idx * 9;
                let s = 0;
                for (let k = 0; k < 9; k++) s += this.f[base + k];
                this.rho[idx] = Math.min(2.5, s);
                totalTurb += s;

                // Diffuse polarity smoothly across neighbors
                if (!this.obstacle[idx]) {
                    const left = x > 0 ? this.signField[idx - 1] : this.signField[idx];
                    const right = x < W - 1 ? this.signField[idx + 1] : this.signField[idx];
                    const up = y > 0 ? this.signField[idx - W] : this.signField[idx];
                    const dn = y < H - 1 ? this.signField[idx + W] : this.signField[idx];
                    const avgS = 0.25 * (left + right + up + dn);
                    this.signField[idx] = 0.82 * this.signField[idx] + 0.18 * avgS;
                }

                // Motor Output Wall (y = 12..15): integrate Net Physical Wall Pressure ("Common Call")
                if (y >= 12) {
                    const wallHit = this.f[base + 4] + this.f[base + 7] + this.f[base + 8] + s * 0.25;
                    if (x <= 4) leftMotorFlux += wallHit;
                    else if (x >= 11) rightMotorFlux += wallHit;
                    else if (x >= 6 && x <= 9) centerPowerFlux += wallHit;
                }
            }
        }

        // 3. Decode Net Motor Wall Pressure into Smooth Controller Modulations!
        const lrTotal = leftMotorFlux + rightMotorFlux;
        if (hasYawEvidence && lrTotal > 0.01) {
            // Instant polarity pressure normalized to [-1, +1]
            const netBias = (leftMotorFlux - rightMotorFlux) / (lrTotal + 0.01);
            this.steerPolarityCorr = 0.82 * this.steerPolarityCorr + 0.18 * Math.max(-1, Math.min(1, netBias * 1.15));
            this.steerSign = (this.steerPolarityCorr >= 0.0) ? 1.0 : -1.0;
        }

        // Center power cavity increases throttle gain smoothly when acceleration drops
        const targetThrGain = 1.0 + Math.min(1.45, centerPowerFlux * 10.5);
        this.throttleGain = 0.88 * this.throttleGain + 0.12 * targetThrGain;

        // Turbulence + corner stall dynamically tightens Pure Pursuit lookahead radius
        this.turbulence = Math.min(1.0, totalTurb / 32.0);
        const tighten = Math.min(0.32, this.faultActivity * 0.22 + cornerStall * 0.15);
        this.lookaheadScale = 0.90 * this.lookaheadScale + 0.10 * (1.0 - tighten);
    }
}
