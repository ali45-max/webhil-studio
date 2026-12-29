// ============================================================================
// WebHIL Studio - Hybrid Driving Stack:
// Lower Layer: Ali Arpacı's Anti-Orbit Pure Pursuit + 3.5m Densified A* +
//              14-Candidate Kinematic MPC U-Turn (from stm32-autonomous-hil-sim)
// Upper Layer: 16x16 D2Q9 Wave / Phonon Reafference Cortex (Anomalies & Gains)
// ============================================================================

import { D2Q9Cortex } from "./d2q9_cortex.js?v=20";
import { STM32VCU, ExtendedKalmanFilter5, VCU_CONST } from "./stm32_vcu.js?v=20";

function wrapRad(a) {
    while (a > Math.PI) a -= 2 * Math.PI;
    while (a < -Math.PI) a += 2 * Math.PI;
    return a;
}

function densifyPath(rawPath, stepM = 3.5) {
    if (!rawPath || rawPath.length < 2) return rawPath || [];
    const out = [];
    for (let i = 0; i < rawPath.length - 1; i++) {
        const a = rawPath[i], b = rawPath[i + 1];
        const segLen = Math.hypot(b.x - a.x, b.z - a.z);
        const steps = Math.max(1, Math.floor(segLen / stepM));
        for (let s = 0; s < steps; s++) {
            const t = s / steps;
            out.push({ x: a.x + (b.x - a.x) * t, z: a.z + (b.z - a.z) * t });
        }
    }
    out.push({ ...rawPath[rawPath.length - 1] });
    return out;
}

function pointInPolyOrNearEdge(px, pz, pts, pad) {
    let inside = false;
    const padSq = pad * pad;
    for (let i = 0, j = pts.length - 1; i < pts.length; j = i++) {
        const xi = pts[i].x, zi = pts[i].z;
        const xj = pts[j].x, zj = pts[j].z;
        if (((zi > pz) !== (zj > pz)) && (px < ((xj - xi) * (pz - zi)) / ((zj - zi) || 1e-9) + xi)) {
            inside = !inside;
        }
        if (pad > 0) {
            const dx = xj - xi, dz = zj - zi;
            const lenSq = dx * dx + dz * dz;
            if (lenSq > 1e-6) {
                const t = Math.max(0, Math.min(1, ((px - xi) * dx + (pz - zi) * dz) / lenSq));
                const cx = xi + t * dx, cz = zi + t * dz;
                const d2 = (px - cx) * (px - cx) + (pz - cz) * (pz - cz);
                if (d2 < padSq) return true;
            }
        }
    }
    return inside;
}

export class SimWorld {
    constructor() {
        this.roadGrid = [-36, -12, 12, 36]; // Synthetic grid avenues
        this.mapMode = "grid";               // "grid" | "osm"
        this.mapVersion = 1;
        this.mapLabel = "Synthetic HIL City";
        this.currentStreet = "Synthetic Grid Ave";
        this.worldBound = 44.0;
        this.buildings = [];
        this.roadEdges = [];
        this.roadPolylines = [];
        this.osmNodes = new Map();
        this.osmAdj = new Map();
        this.osmRegion = null;
        this.dynamicObstacles = [];
        this.parkGoal = { x: 36, z: -28, yaw: Math.PI * 0.5 };
        this.waypoints = [];
        this.lidarRays = new Float32Array(72); // 72 rays @ 5 deg
        this.lidarHits = [];
        this.cortex = new D2Q9Cortex();
        this.vcu = new STM32VCU();
        this.ekfNav = new ExtendedKalmanFilter5(0, 0, 0);
        this.vcuHeartbeat = 0;
        this.hwEstop = false;
        this.routeAlphaDeg = 0;
        this.routeDistGoal = 0;
        this.vcuState = {
            cmd: "N", rpmStep: 1, dac: 0, pa4Volts: 0, steerTargetSteps: 0,
            steerCurSteps: 0, brakeCurSteps: 4000, encoderCount: 0,
            hallPeriodUs: 0, estopActive: false, brakeLampOn: false, signals: 0
        };

        this.resetMission("city");
    }

    _initControlState() {
        this.controllerMode = this.controllerMode || "adaptive";
        this.faultSteerFlip = false;
        this.faultThrottleDrop = false;
        this.faultLidarNoise = false;
        this.hwEstop = false;

        this.cortex.reset();
        this.vcu.reset();
        if (this.car) this.ekfNav.reset(this.car.x, this.car.z, this.car.yaw);
        this.estSteerCorr = 1.0;
        this.estSteerSign = 1.0;
        this.predSteer = 0;
        this.prevSteerCmd = 0;
        this.prevThrottleCmd = 0;
        this.prevV = 0;
        this.stuckTimer = 0;
        this.crashCount = 0;
        this.missionTime = 0;
        this.goalReached = false;

        this.autoState = "LANE_FOLLOW"; // "LANE_FOLLOW" | "MPC_UTURN" | "REVERSE_RECOVER" | "RECOVER_TURN" | "PARKED"
        this.mpcPrevGear = 1;
        this.mpcGearHoldT = 0;
        this.mpcStallT = 0;
        this.lockedUturnYaw = this.car ? this.car.yaw : 0;
        this.lockedUturnPt = { x: this.car ? this.car.x : 0, z: this.car ? this.car.z : 0 };
        this.mpcBestTraj = [];
        this.reverseArcPts = [];
        this.reverseArcTimer = 0;
        this.uturnTimer = 0;
        this.uturnBraking = false;
        this.recoverTimer = 0;
        this.recoverTargetYaw = this.car ? this.car.yaw : 0;
        this.turnDirSign = 1;
        this.consecutiveStucks = 0;
        this.lastStuckTime = -10.0;
        this.turnCooldownT = 0;
        this.tempAvoidPts = [];
    }

    resetMission(preset = "city") {
        if (preset === "osm" && this.osmRegion) {
            this.loadOsmRegion(this.osmRegion);
            return;
        }
        this.preset = preset;
        this.mapMode = "grid";
        this.mapLabel = preset === "uturn" ? "MPC U-Turn Testbed" : "Synthetic 4x4 City";
        this.currentStreet = "Synthetic Grid Ave";
        this.worldBound = 44.0;
        this.buildings = [];
        this.roadEdges = [];
        this.roadPolylines = [];
        this.osmNodes = new Map();
        this.osmAdj = new Map();
        this.dynamicObstacles = [];

        const centers = [-24, 0, 24];
        let s = 4219;
        const rnd = () => { s = (s * 1664525 + 1013904223) >>> 0; return (s >>> 8) / 16777216; };
        for (const cx of centers) {
            for (const cz of centers) {
                const h = 5.5 + rnd() * 14.0;
                const w = 13.0 + rnd() * 2.5;
                const d = 13.0 + rnd() * 2.5;
                this.buildings.push({
                    x: cx, z: cz, cx, cz, w, d, h,
                    minX: cx - w * 0.5, maxX: cx + w * 0.5,
                    minZ: cz - d * 0.5, maxZ: cz + d * 0.5
                });
            }
        }

        if (preset === "uturn") {
            this.car = { x: -12, z: 24, yaw: -Math.PI * 0.5, v: 0, steer: 0, throttle: 0, brake: 0 };
            this.parkGoal = { x: 12, z: 24, yaw: Math.PI * 0.5 };
            this.dynamicObstacles.push({ x: -12, z: 4, w: 4.5, d: 3.0, h: 1.8 });
        } else {
            this.car = { x: -36, z: 28, yaw: -Math.PI * 0.5, v: 0, steer: 0, throttle: 0, brake: 0 };
            this.parkGoal = { x: 36, z: -28, yaw: Math.PI * 0.5 };
        }

        this.ekf = { x: this.car.x, z: this.car.z, yaw: this.car.yaw, sigma: 0.45 };
        this._initControlState();
        this.prevYaw = this.car.yaw;
        this.mapVersion++;
        this.computeAStarRoute();

        while (this.waypoints.length > 1 &&
               Math.hypot(this.waypoints[0].x - this.car.x, this.waypoints[0].z - this.car.z) < 7.0) {
            this.waypoints.shift();
        }
        this._checkInitialUTurn();
    }

    /**
     * Loads a real OpenStreetMap ENU road graph & 3D building footprints from osm_map.js.
     */
    loadOsmRegion(region) {
        this.osmRegion = region;
        this.preset = "osm";
        this.mapMode = "osm";
        this.mapLabel = `OSM: ${region.label} (${region.lat.toFixed(4)}, ${region.lon.toFixed(4)})`;
        this.worldBound = 260.0;
        this.dynamicObstacles = [];
        this.osmNodes = region.nodes;
        this.osmAdj = region.adj;
        this.roadEdges = region.edges;
        this.roadPolylines = region.roadPolylines || [];

        // Pick largest connected component near map center for reliable A* routes
        const visited = new Set();
        let bestComp = [];
        for (const nid of region.nodes.keys()) {
            if (visited.has(nid)) continue;
            const comp = [];
            const q = [nid];
            visited.add(nid);
            while (q.length > 0) {
                const u = q.shift();
                comp.push(u);
                for (const e of (region.adj.get(u) || [])) {
                    if (!visited.has(e.to)) {
                        visited.add(e.to);
                        q.push(e.to);
                    }
                }
            }
            if (comp.length > bestComp.length) bestComp = comp;
        }
        const compSet = new Set(bestComp.length > 0 ? bestComp : region.nodes.keys());

        // Spawn on a connected drivable road segment closest to center (prefer wider primary/secondary roads)
        let bestEdge = region.edges[0];
        let bestEdgeScore = 1e9;
        for (const e of region.edges) {
            if (!compSet.has(e.u) || !compSet.has(e.v)) continue;
            if (e.struct === "BRIDGE" || e.struct === "TUNNEL") continue;
            const mx = 0.5 * (e.x1 + e.x2), mz = 0.5 * (e.z1 + e.z2);
            const score = Math.hypot(mx, mz) - (e.width * 2.5);
            if (score < bestEdgeScore) {
                bestEdgeScore = score;
                bestEdge = e;
            }
        }
        const startYaw = Math.atan2(bestEdge.z2 - bestEdge.z1, bestEdge.x2 - bestEdge.x1);
        const startX = 0.5 * (bestEdge.x1 + bestEdge.x2);
        const startZ = 0.5 * (bestEdge.z1 + bestEdge.z2);
        this.currentStreet = bestEdge?.name || `${bestEdge?.hw || "urban"} road`;

        this.car = { x: startX, z: startZ, yaw: startYaw, v: 0, steer: 0, throttle: 0, brake: 0 };
        this.ekf = { x: startX, z: startZ, yaw: startYaw, sigma: 0.45 };

        // Pick a reachable destination node ~85m-165m away on the connected graph
        let goalNode = region.nodes.get(bestEdge.v);
        let bestGoalScore = -1e9;
        for (const nid of compSet) {
            const nd = region.nodes.get(nid);
            const dist = Math.hypot(nd.x - startX, nd.z - startZ);
            if (dist < 45 || dist > 175) continue;
            const deg = (region.adj.get(nid) || []).length;
            const score = deg * 15 - Math.abs(dist - 110);
            if (score > bestGoalScore) {
                bestGoalScore = score;
                goalNode = nd;
            }
        }
        this.parkGoal = { x: goalNode.x, z: goalNode.z, yaw: startYaw };

        // Keep buildings outside immediate spawn clearance so car never starts clipped inside mapped footprints
        this.buildings = region.buildings.filter((b) => {
            if (Math.hypot(b.cx - startX, b.cz - startZ) < 4.5) return false;
            return !pointInPolyOrNearEdge(startX, startZ, b.pts, 2.5);
        });

        this._initControlState();
        this.prevYaw = this.car.yaw;
        this.mapVersion++;
        this.computeAStarRoute();
        this._checkInitialUTurn();
    }

    snapToRoad(x, z) {
        if (this.mapMode !== "osm" || this.roadEdges.length === 0) {
            return { x: Math.max(-36, Math.min(36, x)), z: Math.max(-36, Math.min(36, z)), nodeId: null, streetName: "Synthetic Grid Ave", roadWidth: 8.4 };
        }
        let bestD = 1e9, bestPt = { x, z }, bestNodeId = null, streetName = "Urban Street", roadWidth = 7.0;
        for (const e of this.roadEdges) {
            const dx = e.x2 - e.x1, dz = e.z2 - e.z1;
            const lenSq = dx * dx + dz * dz;
            if (lenSq < 0.1) continue;
            const t = Math.max(0, Math.min(1, ((x - e.x1) * dx + (z - e.z1) * dz) / lenSq));
            const px = e.x1 + t * dx, pz = e.z1 + t * dz;
            const d = Math.hypot(x - px, z - pz);
            if (d < bestD) {
                bestD = d;
                bestPt = { x: px, z: pz };
                bestNodeId = t < 0.5 ? e.u : e.v;
                streetName = e.name || `${e.hw} road`;
                roadWidth = e.width || 7.0;
            }
        }
        return { x: bestPt.x, z: bestPt.z, nodeId: bestNodeId, streetName, roadWidth };
    }

    setGoalAt(x, z) {
        const snapped = this.snapToRoad(x, z);
        this.parkGoal = { x: snapped.x, z: snapped.z, yaw: this.car.yaw };
        this.goalReached = false;
        this.autoState = "LANE_FOLLOW";
        this.mpcBestTraj = [];
        this.recoverTimer = 0;
        this.uturnTimer = 0;
        this.turnCooldownT = 0;
        this.computeAStarRoute();
        this._checkInitialUTurn();
    }

    /**
     * Exact port of compute_initial_uturn_target() from main_sim.py:
     * If the first meaningful route segment is > 95 deg behind the car's heading,
     * immediately brake in-place and engage compact MPC U-Turn instead of looping wide.
     */
    _checkInitialUTurn() {
        if (!this.waypoints || this.waypoints.length === 0) return;
        let wp = this.waypoints[this.waypoints.length - 1];
        for (const p of this.waypoints) {
            if (Math.hypot(p.x - this.car.x, p.z - this.car.z) >= 4.0) {
                wp = p;
                break;
            }
        }
        const dx = wp.x - this.car.x, dz = wp.z - this.car.z;
        if (Math.hypot(dx, dz) < 2.0) return;
        const targetYaw = Math.atan2(dz, dx);
        const errDeg = Math.abs((wrapRad(targetYaw - this.car.yaw) * 180) / Math.PI);
        if (errDeg > 95.0) {
            this.lockedUturnYaw = targetYaw;
            this.lockedUturnPt = { x: this.car.x, z: this.car.z };
            this.autoState = "MPC_UTURN";
            this.uturnTimer = 0;
            this.uturnBraking = Math.abs(this.car.v) > 0.45;
            this.mpcGearHoldT = 0;
            this.mpcStallT = 0;
            this.mpcPrevGear = 1;
            this.stuckTimer = 0;
        }
    }

    addObstacle(x, z) {
        this.dynamicObstacles.push({ x, z, w: 3.4, d: 3.4, h: 1.7 });
        this.computeAStarRoute();
    }

    computeAStarRoute() {
        if (this.mapMode === "osm" && this.osmNodes.size > 0) {
            this._computeOsmAStar();
            return;
        }
        const coords = [-36, -24, -12, 0, 12, 24, 36];
        const nodes = [];
        for (const x of coords) {
            for (const z of coords) {
                if (!this.roadGrid.includes(x) && !this.roadGrid.includes(z)) continue;
                nodes.push({ x, z, blocked: this.isPointBlocked(x, z, 1.9) });
            }
        }
        const nearest = (px, pz) => {
            let best = 0, bd = 1e9;
            for (let i = 0; i < nodes.length; i++) {
                if (nodes[i].blocked) continue;
                const d = Math.hypot(nodes[i].x - px, nodes[i].z - pz);
                if (d < bd) { bd = d; best = i; }
            }
            return best;
        };
        const start = nearest(this.car.x, this.car.z);
        const goal = nearest(this.parkGoal.x, this.parkGoal.z);

        const open = new Set([start]);
        const came = new Map();
        const g = new Float64Array(nodes.length).fill(1e9);
        const f = new Float64Array(nodes.length).fill(1e9);
        g[start] = 0;
        f[start] = Math.hypot(nodes[goal].x - nodes[start].x, nodes[goal].z - nodes[start].z);

        while (open.size > 0) {
            let cur = -1, bf = 1e9;
            for (const id of open) if (f[id] < bf) { bf = f[id]; cur = id; }
            if (cur === goal) {
                const path = [];
                let c = cur;
                while (c !== undefined) {
                    path.push({ x: nodes[c].x, z: nodes[c].z });
                    c = came.get(c);
                }
                path.reverse();
                this.waypoints = densifyPath(path, 3.5);
                return;
            }
            open.delete(cur);
            for (let nb = 0; nb < nodes.length; nb++) {
                if (nb === cur || nodes[nb].blocked) continue;
                const dx = Math.abs(nodes[nb].x - nodes[cur].x);
                const dz = Math.abs(nodes[nb].z - nodes[cur].z);
                if (!((dx === 12 && dz === 0) || (dz === 12 && dx === 0))) continue;
                const mx = 0.5 * (nodes[nb].x + nodes[cur].x);
                const mz = 0.5 * (nodes[nb].z + nodes[cur].z);
                if (this.isPointBlocked(mx, mz, 1.8)) continue;
                const tg = g[cur] + 12.0;
                if (tg < g[nb]) {
                    came.set(nb, cur);
                    g[nb] = tg;
                    f[nb] = tg + Math.hypot(nodes[goal].x - nodes[nb].x, nodes[goal].z - nodes[nb].z);
                    open.add(nb);
                }
            }
        }
        this.waypoints = [{ x: this.parkGoal.x, z: this.parkGoal.z }];
    }

    _computeOsmAStar() {
        const startSnap = this.snapToRoad(this.car.x, this.car.z);
        const goalSnap = this.snapToRoad(this.parkGoal.x, this.parkGoal.z);
        const startId = startSnap.nodeId;
        const goalId = goalSnap.nodeId;
        if (!startId || !goalId || !this.osmNodes.has(startId) || !this.osmNodes.has(goalId)) {
            this.waypoints = [{ x: this.parkGoal.x, z: this.parkGoal.z }];
            return;
        }
        const gNode = this.osmNodes.get(goalId);
        const open = new Set([startId]);
        const came = new Map();
        const g = new Map([[startId, 0]]);
        const f = new Map([[startId, Math.hypot(gNode.x - this.car.x, gNode.z - this.car.z)]]);

        let iters = 0;
        while (open.size > 0 && iters++ < 2500) {
            let cur = null, bf = 1e9;
            for (const id of open) {
                const fv = f.get(id) ?? 1e9;
                if (fv < bf) { bf = fv; cur = id; }
            }
            if (cur === goalId) {
                const path = [];
                let c = cur;
                while (c !== undefined) {
                    const nd = this.osmNodes.get(c);
                    path.push({ x: nd.x, z: nd.z });
                    c = came.get(c);
                }
                path.reverse();
                path.push({ x: this.parkGoal.x, z: this.parkGoal.z });
                this.waypoints = densifyPath(path, 3.5);
                return;
            }
            open.delete(cur);
            const curNd = this.osmNodes.get(cur);
            const curG = g.get(cur) ?? 1e9;
            for (const edge of (this.osmAdj.get(cur) || [])) {
                const nbNd = this.osmNodes.get(edge.to);
                const sdx = nbNd.x - curNd.x, sdz = nbNd.z - curNd.z;
                const sLenSq = sdx * sdx + sdz * sdz;
                const segDist = (px, pz) => {
                    if (sLenSq < 0.05) return Math.hypot(px - curNd.x, pz - curNd.z);
                    const t = Math.max(0, Math.min(1, ((px - curNd.x) * sdx + (pz - curNd.z) * sdz) / sLenSq));
                    return Math.hypot(px - (curNd.x + t * sdx), pz - (curNd.z + t * sdz));
                };
                let obsCost = 0;
                for (const o of this.dynamicObstacles) {
                    if (segDist(o.x, o.z) < 3.0) {
                        obsCost = 4500.0;
                        break;
                    }
                }
                if (obsCost === 0 && this.tempAvoidPts) {
                    for (const tp of this.tempAvoidPts) {
                        if (segDist(tp.x, tp.z) < 3.2) {
                            obsCost = 4500.0;
                            break;
                        }
                    }
                }
                const tg = curG + edge.cost + obsCost;
                if (tg < (g.get(edge.to) ?? 1e9)) {
                    came.set(edge.to, cur);
                    g.set(edge.to, tg);
                    f.set(edge.to, tg + Math.hypot(gNode.x - nbNd.x, gNode.z - nbNd.z));
                    open.add(edge.to);
                }
            }
        }
        this.waypoints = [{ x: this.parkGoal.x, z: this.parkGoal.z }];
    }

    isPointBlocked(x, z, pad = 1.0) {
        if (Math.abs(x) > this.worldBound || Math.abs(z) > this.worldBound) return true;
        const bPad = this.mapMode === "osm" ? pad * 0.72 : pad;
        for (const b of this.buildings) {
            if (x < b.minX - bPad || x > b.maxX + bPad || z < b.minZ - bPad || z > b.maxZ + bPad) continue;
            if (b.pts) {
                if (pointInPolyOrNearEdge(x, z, b.pts, bPad)) return true;
            } else {
                return true;
            }
        }
        for (const o of this.dynamicObstacles) {
            if (Math.abs(x - o.x) < o.w * 0.5 + pad && Math.abs(z - o.z) < o.d * 0.5 + pad) return true;
        }
        return false;
    }

    castLidar() {
        const maxR = 28.0;
        this.lidarHits = [];
        const noiseAmp = this.faultLidarNoise ? 2.4 : 0.08;
        for (let i = 0; i < 72; i++) {
            const ang = this.car.yaw + (i * Math.PI * 2) / 72;
            const ca = Math.cos(ang), sa = Math.sin(ang);
            let dist = maxR;
            for (let t = 1.6; t <= maxR; t += 0.8) {
                const px = this.car.x + ca * t;
                const pz = this.car.z + sa * t;
                if (this.isPointBlocked(px, pz, 0.08)) {
                    dist = t;
                    break;
                }
            }
            const noisy = Math.max(0.8, Math.min(maxR, dist + (Math.random() - 0.5) * noiseAmp));
            this.lidarRays[i] = noisy;
            this.lidarHits.push({
                x: this.car.x + ca * dist,
                z: this.car.z + sa * dist,
                hit: dist < maxR - 0.5
            });
        }
    }

    /**
     * Exact port of compute_pure_pursuit_steer from autonomy_stack.py
     * upgraded with dynamic speed-adaptive lookahead governed by D2Q9Cortex.
     */
    _computePurePursuit(lookaheadScale = 1.0) {
        if (this.waypoints.length === 0) {
            return { steerRad: 0, speedScale: 1.0, alphaDeg: 0, reached: true };
        }
        const L = 2.65;
        const fwdX = Math.cos(this.ekf.yaw);
        const fwdZ = Math.sin(this.ekf.yaw);

        // Anti-Orbit pruning: pop waypoints passed behind front bumper
        while (this.waypoints.length > 1) {
            const wp = this.waypoints[0];
            const dx = wp.x - this.car.x, dz = wp.z - this.car.z;
            const dist = Math.hypot(dx, dz);
            const dotFwd = (dx * fwdX + dz * fwdZ) / Math.max(0.1, dist);
            if (dist < 4.0 || (dotFwd < -0.10 && dist < 9.5)) {
                this.waypoints.shift();
            } else {
                break;
            }
        }

        const lookahead = Math.max(4.0, Math.min(8.2, 3.8 + 0.52 * Math.abs(this.car.v))) * lookaheadScale;
        let targetPt = this.waypoints[this.waypoints.length - 1];
        for (const wp of this.waypoints) {
            if (Math.hypot(wp.x - this.car.x, wp.z - this.car.z) >= lookahead) {
                targetPt = wp;
                break;
            }
        }

        // Dynamic Crate / Obstacle Lateral Bypass (prevents head-on loops on single-edge boulevards!)
        let bypassing = false;
        let dirX = targetPt.x - this.car.x, dirZ = targetPt.z - this.car.z;
        const tLen = Math.hypot(dirX, dirZ);
        if (tLen > 2.5 && this.dynamicObstacles.length > 0) {
            const ux = dirX / tLen, uz = dirZ / tLen;
            const nx = -uz, nz = ux;
            let bestObs = null, bestObsDist = 16.0;
            for (const o of this.dynamicObstacles) {
                const ox = o.x - this.car.x, oz = o.z - this.car.z;
                const dist = Math.hypot(ox, oz);
                const projAlong = ox * ux + oz * uz;
                const projFwd = ox * fwdX + oz * fwdZ;
                const perp = Math.abs(ox * nx + oz * nz);
                if (dist < bestObsDist && projFwd > -1.8 && projAlong > -1.5 && projAlong < tLen + 1.5 && perp < 3.4) {
                    bestObsDist = dist;
                    bestObs = o;
                }
            }
            if (bestObs) {
                const latCar = (this.car.x - bestObs.x) * nx + (this.car.z - bestObs.z) * nz;
                const sgnPref = Math.abs(latCar) > 0.55 ? (latCar >= 0 ? 1 : -1) : 1;
                const bypassR = 4.6;
                for (const sgn of [sgnPref, -sgnPref]) {
                    const cx = bestObs.x + ux * 2.2 + nx * sgn * bypassR;
                    const cz = bestObs.z + uz * 2.2 + nz * sgn * bypassR;
                    if (!this.isPointBlocked(cx, cz, 0.95)) {
                        targetPt = { x: cx, z: cz };
                        bypassing = true;
                        break;
                    }
                }
            }
        }

        const dx = targetPt.x - this.car.x;
        const dz = targetPt.z - this.car.z;
        const ld = Math.max(2.2, Math.hypot(dx, dz));
        const targetYaw = Math.atan2(dz, dx);
        const alpha = wrapRad(targetYaw - this.ekf.yaw);
        const alphaDeg = (alpha * 180) / Math.PI;

        const steerRad = Math.max(-0.56, Math.min(0.56, Math.atan2(2.0 * L * Math.sin(alpha), ld)));
        const absErr = Math.abs(alphaDeg);
        const speedScale = absErr > 35.0 ? 0.45 : (absErr > 18.0 ? 0.70 : 1.0);
        return { steerRad, speedScale, alphaDeg, targetYaw, bypassing, reached: false };
    }

    _getRearAxlePos(x, z, yaw) {
        const halfWb = 1.325; // 2.65m wheelbase * 0.5
        return { x: x - Math.cos(yaw) * halfWb, z: z - Math.sin(yaw) * halfWb };
    }

    /**
     * Port of build_precision_reverse_park_path & r_turn circular arc builder from main_sim.py
     * Builds a smooth collision-checked circular arc using minimum turn radius r_turn = L / tan(34 deg).
     */
    _buildTurnArc(goalYaw, turnDirSign, reverse = true) {
        const L = 2.65;
        const maxRad = (34.0 * Math.PI) / 180;
        const dtArc = 0.14;
        const vArc = reverse ? -4.0 : 4.4;
        const steerRad = (reverse ? -turnDirSign : turnDirSign) * maxRad;
        const tanD = Math.tan(steerRad);

        let x = this.car.x, z = this.car.z, yaw = this.car.yaw;
        const pts = [];
        for (let i = 0; i < 12; i++) {
            const yawRate = (vArc / L) * tanD;
            yaw = wrapRad(yaw + yawRate * dtArc);
            x += Math.cos(yaw) * vArc * dtArc;
            z += Math.sin(yaw) * vArc * dtArc;
            if (i >= 2 && this.isPointBlocked(x, z, 0.85)) break;
            const ref = reverse ? this._getRearAxlePos(x, z, yaw) : { x, z };
            pts.push({ x: ref.x, z: ref.z });
            if (Math.abs(wrapRad(goalYaw - yaw)) < 0.45 && i >= 3) break;
        }
        return pts;
    }

    /**
     * Exact port of precision_track_trajectory(reverse=True/False) from main_sim.py
     * Uses rear-axle reference + negated Ackermann steering while backing up along circular arcs.
     */
    _precisionTrackArc(trajPts, reverse = true) {
        if (!trajPts || trajPts.length === 0) return { steerRad: 0, reached: true, distGoal: 0 };
        const L = 2.65;
        const ref = reverse ? this._getRearAxlePos(this.car.x, this.car.z, this.ekf.yaw) : { x: this.car.x, z: this.car.z };
        const fx = Math.cos(this.ekf.yaw), fz = Math.sin(this.ekf.yaw);
        const moveFx = reverse ? -fx : fx;
        const moveFz = reverse ? -fz : fz;

        while (trajPts.length > 1) {
            const tp = trajPts[0];
            const dx = tp.x - ref.x, dz = tp.z - ref.z;
            const dist = Math.hypot(dx, dz);
            const dotM = dx * moveFx + dz * moveFz;
            if (dist < 1.15 || (dist < 2.8 && dotM < 0)) trajPts.shift();
            else break;
        }

        const goal = trajPts[trajPts.length - 1];
        const distGoal = Math.hypot(goal.x - ref.x, goal.z - ref.z);
        if (distGoal < 0.65 && trajPts.length <= 1) return { steerRad: 0, reached: true, distGoal };

        const lookIdx = Math.min(trajPts.length - 1, reverse ? 1 : 2);
        const lp = trajPts[lookIdx];
        const ldx = lp.x - ref.x, ldz = lp.z - ref.z;
        const ld = Math.max(0.55, Math.hypot(ldx, ldz));

        const desiredBodyYaw = reverse ? Math.atan2(-ldz, -ldx) : Math.atan2(ldz, ldx);
        const alpha = wrapRad(desiredBodyYaw - this.ekf.yaw);
        const deltaRad = reverse
            ? Math.atan2(-2.0 * L * Math.sin(alpha), ld)
            : Math.atan2( 2.0 * L * Math.sin(alpha), ld);

        const maxRad = (34.0 * Math.PI) / 180;
        return {
            steerRad: Math.max(-maxRad, Math.min(maxRad, deltaRad)),
            reached: false,
            distGoal
        };
    }

    /**
     * Compact narrow-street Kinematic MPC U-Turn rollout (dt=0.14s, horizon=5 -> fits ~3.2m urban lanes)
     */
    _mpcRolloutUTurn(goalYaw, refPt, frontCone, rearMin) {
        const steerCandidatesDeg = [-34, -24, -14, 0, 14, 24, 34];
        const gearCandidates = [1, -1];
        const horizonSteps = 5;
        const dtStep = 0.14;
        const L = 2.65;

        const currErrDeg = Math.abs((wrapRad(goalYaw - this.ekf.yaw) * 180) / Math.PI);
        const errSignedDeg = (wrapRad(goalYaw - this.ekf.yaw) * 180) / Math.PI;
        let bestScore = -1e12;
        let bestAction = null;
        let bestTraj = [];

        for (const gear of gearCandidates) {
            if (gear > 0 && frontCone < 2.2) continue;
            if (gear < 0 && rearMin < 2.0) continue;
            const vSim = gear > 0 ? 4.4 : -4.0;

            for (const steerDeg of steerCandidatesDeg) {
                if (Math.abs(steerDeg) < 5 && currErrDeg > 40) continue;
                let x = this.car.x, z = this.car.z, yaw = this.car.yaw;
                const tanD = Math.tan((steerDeg * Math.PI) / 180);
                const traj = [];
                let validSteps = 0;
                let maxLatPen = 0;

                for (let k = 0; k < horizonSteps; k++) {
                    const yawRate = (vSim / L) * tanD;
                    yaw = wrapRad(yaw + yawRate * dtStep);
                    x += Math.cos(yaw) * vSim * dtStep;
                    z += Math.sin(yaw) * vSim * dtStep;
                    if (this.isPointBlocked(x, z, 0.80)) break;
                    if (this.mapMode === "osm") {
                        const sn = this.snapToRoad(x, z);
                        const lat = Math.hypot(x - sn.x, z - sn.z);
                        if (lat > maxLatPen) maxLatPen = lat;
                    }
                    validSteps++;
                    traj.push({ x, z });
                }
                if (validSteps < 2) continue;

                const endErrDeg = Math.abs((wrapRad(goalYaw - yaw) * 180) / Math.PI);
                const yawImprove = currErrDeg - endErrDeg;
                const distRef = refPt ? Math.hypot(x - refPt.x, z - refPt.z) : 0;
                const snapEnd = this.snapToRoad(x, z);
                const roadCenterPen = this.mapMode === "osm" ? Math.hypot(x - snapEnd.x, z - snapEnd.z) : 0;
                const steerMag = Math.abs(steerDeg) / 34.0;

                let score = (yawImprove * 16.0) + (validSteps * 6.0) - (endErrDeg * 1.1) - (distRef * 0.14) - (roadCenterPen * 1.6) - (maxLatPen * 2.4) + (steerMag * 10.0);
                if (gear === this.mpcPrevGear && this.mpcStallT < 0.40) score += 15.0;
                else if (gear !== this.mpcPrevGear && this.mpcStallT >= 0.40) score += 35.0;
                else if (this.mpcGearHoldT < 0.50 && this.mpcStallT < 0.40) score -= 22.0;

                if (score > bestScore) {
                    bestScore = score;
                    bestAction = { steerDeg, gear, endErrDeg };
                    bestTraj = traj;
                }
            }
        }

        if (!bestAction) {
            const forcedGear = rearMin >= frontCone ? -1 : 1;
            const fbSteerDeg = forcedGear > 0 ? (errSignedDeg >= 0 ? 34 : -34) : (errSignedDeg >= 0 ? -34 : 34);
            return { steerDeg: fbSteerDeg, gear: forcedGear, traj: [] };
        }
        return { steerDeg: bestAction.steerDeg, gear: bestAction.gear, traj: bestTraj };
    }

    step(dt, manualInput = { throttle: 0, steer: 0 }, externalCmd = null) {
        this.missionTime += dt;
        this.castLidar();
        if (this.mapMode === "osm" && (Math.floor(this.missionTime * 60) % 15 === 0)) {
            this.currentStreet = this.snapToRoad(this.car.x, this.car.z).streetName;
        }

        const distGoal = Math.hypot(this.parkGoal.x - this.car.x, this.parkGoal.z - this.car.z);
        if (distGoal < 3.5) {
            this.goalReached = true;
            this.autoState = "PARKED";
            this.mpcBestTraj = [];
        }

        // Extract front/rear/left/right + diagonal fender LiDAR clearance
        let avoidSteer = 0.0;
        let frontMin = 28.0;
        let frontLeftDiag = 28.0;
        let frontRightDiag = 28.0;
        let rearMin = 28.0;
        let leftClear = 0.0, rightClear = 0.0;
        let avoidCount = 0;
        for (let i = 0; i < 72; i++) {
            const normA = wrapRad((i * Math.PI * 2) / 72);
            const d = this.lidarRays[i];
            if (normA > 0.15 && normA < 1.35) rightClear += d;
            if (normA < -0.15 && normA > -1.35) leftClear += d;
            if (Math.abs(normA) < 0.34 && d < frontMin) frontMin = d;
            if (normA >= 0.34 && normA < 1.05 && d < frontRightDiag) frontRightDiag = d;
            if (normA <= -0.34 && normA > -1.05 && d < frontLeftDiag) frontLeftDiag = d;
            if (Math.abs(normA) > 2.65 && d < rearMin) rearMin = d;
            if (Math.abs(normA) < 0.72 && d < 7.2) {
                avoidSteer += (normA > 0 ? -1 : 1) * ((7.2 - d) / 7.2);
                avoidCount++;
            }
        }
        if (avoidCount > 0) avoidSteer = (avoidSteer / avoidCount) * 0.45;

        // Dynamic AEB Brake Carpet stopping distance check from main_sim.py
        const stopDistM = Math.max(2.0, (this.car.v * this.car.v) / (2.0 * 7.2));
        const aebAlert = this.car.v > 1.2 && frontMin < stopDistM + 0.5;

        const isAdaptive = this.controllerMode === "adaptive";
        let cmdThrottle = 0, cmdSteer = 0;
        let vcuCmd = "N", targetSpeedCmd = 0;
        let rawTurnAlphaDeg = 0;
        let turnSignals = 0;

        if (this.hwEstop) {
            this.routeDistGoal = distGoal;
            this.autoState = "HW E-STOP";
            this.mpcBestTraj = [];
            vcuCmd = "B";
            cmdSteer = 0;
            cmdThrottle = -1.0;
            turnSignals = 3;
        } else if (this.controllerMode === "manual") {
            this.autoState = "MANUAL";
            this.mpcBestTraj = [];
            cmdThrottle = manualInput.throttle;
            cmdSteer = manualInput.steer;
            vcuCmd = Math.abs(cmdThrottle) < 0.05 ? "N" : (cmdThrottle >= 0 ? "W" : "S");
            targetSpeedCmd = Math.abs(cmdThrottle) * 9.2;
            turnSignals = (cmdSteer < -0.15 ? 1 : 0) | (cmdSteer > 0.15 ? 2 : 0);
        } else if (this.controllerMode === "webserial") {
            const ppWs = this._computePurePursuit(1.0);
            this.routeAlphaDeg = ppWs.alphaDeg || 0;
            this.routeDistGoal = distGoal;
            this.mpcBestTraj = [];
            const nowMs = typeof performance !== "undefined" ? performance.now() : Date.now();
            const linkFresh = externalCmd && externalCmd.lastRxMs > 0 && (nowMs - externalCmd.lastRxMs) < 1200;
            if (!linkFresh) {
                this.autoState = "WAIT STM32 TX...";
                vcuCmd = "B";
                cmdThrottle = 0;
                cmdSteer = 0;
                targetSpeedCmd = 0;
                turnSignals = 3;
            } else {
                this.autoState = externalCmd.estop ? "STM32 E-STOP" : "WEBSERIAL HIL";
                cmdThrottle = externalCmd.throttle;
                cmdSteer = externalCmd.steer;
                vcuCmd = externalCmd.estop ? "B" : (Math.abs(cmdThrottle) < 0.04 ? "B" : (cmdThrottle >= 0 ? "W" : "S"));
                targetSpeedCmd = Math.abs(cmdThrottle) * 9.2;
                turnSignals = externalCmd.estop ? 3 : ((cmdSteer < -0.15 ? 1 : 0) | (cmdSteer > 0.15 ? 2 : 0));
            }
        } else if (this.goalReached) {
            this.mpcBestTraj = [];
            vcuCmd = "B";
            cmdThrottle = -0.3;
            cmdSteer = 0;
            targetSpeedCmd = 0;
        } else {
            this.turnCooldownT = Math.max(0, this.turnCooldownT - dt);
            const pp = this._computePurePursuit(isAdaptive ? this.cortex.lookaheadScale : 1.0);
            this.routeAlphaDeg = pp.alphaDeg || 0;
            this.routeDistGoal = distGoal;
            rawTurnAlphaDeg = pp.alphaDeg;

            // Transition checks from LANE_FOLLOW (matches main_sim.py FSM)
            if (this.autoState === "LANE_FOLLOW") {
                const blockedFront = frontMin < 3.0;
                const stuckSpin = this.stuckTimer > 0.55;
                const sharpTurnReq = Math.abs(pp.alphaDeg) > 95.0 && distGoal > 6.5 && this.turnCooldownT <= 0;

                if (sharpTurnReq && !blockedFront && !stuckSpin) {
                    // Stop cleanly in place and execute compact K-turn / MPC U-Turn
                    this.lockedUturnYaw = pp.targetYaw;
                    this.lockedUturnPt = { x: this.car.x, z: this.car.z };
                    this.autoState = "MPC_UTURN";
                    this.uturnTimer = 0;
                    this.uturnBraking = Math.abs(this.car.v) > 0.45;
                    this.mpcPrevGear = rearMin > 2.5 && frontMin < 4.5 ? -1 : 1;
                    this.mpcGearHoldT = 0;
                    this.mpcStallT = 0;
                    this.stuckTimer = 0;
                } else if (blockedFront || stuckSpin) {
                    // Mark blockage ahead in A*, escalate turn angle if repeating stucks
                    if (this.missionTime - this.lastStuckTime < 12.0) this.consecutiveStucks++;
                    else this.consecutiveStucks = 1;
                    this.lastStuckTime = this.missionTime;

                    this.tempAvoidPts.push({
                        x: this.car.x + Math.cos(this.car.yaw) * 3.5,
                        z: this.car.z + Math.sin(this.car.yaw) * 3.5
                    });
                    if (this.tempAvoidPts.length > 6) this.tempAvoidPts.shift();
                    this.computeAStarRoute();

                    const newPp = this._computePurePursuit(1.0);
                    this.turnDirSign = leftClear > rightClear ? -1 : 1;
                    if (Math.abs(newPp.alphaDeg) > 40 && Math.abs(newPp.alphaDeg) < 155) {
                        this.turnDirSign = newPp.alphaDeg >= 0 ? 1 : -1;
                    }

                    if (rearMin > 2.2) {
                        const escAngleDeg = this.consecutiveStucks >= 2 ? 95.0 : 55.0;
                        this.recoverTargetYaw = wrapRad(this.car.yaw + this.turnDirSign * ((escAngleDeg * Math.PI) / 180));
                        this.reverseArcPts = this._buildTurnArc(this.recoverTargetYaw, this.turnDirSign, true);
                        this.autoState = "REVERSE_RECOVER";
                        this.recoverTimer = this.consecutiveStucks >= 2 ? 1.85 : 1.35;
                        this.stuckTimer = 0;
                    } else {
                        this.lockedUturnYaw = Math.abs(newPp.alphaDeg) > 35 ? newPp.targetYaw : wrapRad(this.car.yaw + Math.PI);
                        this.lockedUturnPt = { x: this.car.x, z: this.car.z };
                        this.autoState = "MPC_UTURN";
                        this.uturnTimer = 0;
                        this.uturnBraking = Math.abs(this.car.v) > 0.45;
                        this.mpcPrevGear = 1;
                        this.mpcGearHoldT = 0;
                        this.mpcStallT = 0;
                        this.stuckTimer = 0;
                    }
                }
            }

            let rawSteer = 0, rawThr = 0;
            let desiredDir = 1;
            let wantSpeed = 0;
            let wantBrake = false;

            if (this.autoState === "REVERSE_RECOVER") {
                turnSignals = 3; // Hazard blinkers while reversing out of blocked corridor
                const brakingDown = this.car.v > 0.35;
                if (brakingDown) {
                    desiredDir = -1;
                    rawSteer = 0;
                    rawThr = -1.0;
                    wantBrake = true;
                    this.mpcBestTraj = this.reverseArcPts;
                } else {
                    this.recoverTimer -= dt;
                    desiredDir = -1;
                    const arcRes = this.reverseArcPts.length >= 2
                        ? this._precisionTrackArc(this.reverseArcPts, true)
                        : { steerRad: -this.turnDirSign * 0.56, reached: false };
                    this.mpcBestTraj = this.reverseArcPts;

                    if (this.recoverTimer <= 0 || rearMin < 1.55 || arcRes.reached) {
                        this.autoState = "RECOVER_TURN";
                        this.recoverTimer = this.consecutiveStucks >= 2 ? 2.4 : 1.6;
                        this.computeAStarRoute();
                        rawSteer = 0;
                        rawThr = 0.0;
                        wantBrake = true;
                        desiredDir = 1;
                    } else {
                        rawSteer = arcRes.steerRad;
                        wantSpeed = 3.8;
                        rawThr = Math.max(-0.85, Math.min(0.4, (-3.8 - this.car.v) * 0.65));
                    }
                }
            } else if (this.autoState === "RECOVER_TURN") {
                turnSignals = this.turnDirSign < 0 ? 1 : 2;
                const brakingDown = this.car.v < -0.35;
                if (brakingDown) {
                    desiredDir = 1;
                    rawSteer = 0;
                    rawThr = 1.0;
                    wantBrake = true;
                    this.mpcBestTraj = [];
                } else {
                    this.recoverTimer -= dt;
                    desiredDir = 1;
                    const errYaw = wrapRad(this.recoverTargetYaw - this.ekf.yaw);
                    const absErrDeg = Math.abs((errYaw * 180) / Math.PI);
                    this.mpcBestTraj = [];

                    if (frontMin < 2.2 && this.recoverTimer < 1.2 && rearMin > 2.2) {
                        const escAngleDeg = 95.0;
                        this.consecutiveStucks++;
                        this.turnDirSign = leftClear > rightClear ? -1 : 1;
                        this.recoverTargetYaw = wrapRad(this.car.yaw + this.turnDirSign * ((escAngleDeg * Math.PI) / 180));
                        this.reverseArcPts = this._buildTurnArc(this.recoverTargetYaw, this.turnDirSign, true);
                        this.autoState = "REVERSE_RECOVER";
                        this.recoverTimer = 1.85;
                        wantBrake = true;
                    } else if (this.recoverTimer <= 0 || (absErrDeg < 22.0 && frontMin > 3.8)) {
                        this.autoState = "LANE_FOLLOW";
                        this.turnCooldownT = 0.55;
                        this.computeAStarRoute();
                        rawSteer = pp.steerRad;
                        wantSpeed = 4.5;
                        rawThr = 0.35;
                    } else {
                        const maxRad = 0.56;
                        rawSteer = Math.max(-maxRad, Math.min(maxRad, errYaw * 1.45));
                        wantSpeed = Math.min(4.8, Math.max(2.6, frontMin * 0.85));
                        rawThr = Math.max(-0.6, Math.min(0.85, (wantSpeed - this.car.v) * 0.60));
                    }
                }
            } else if (this.autoState === "MPC_UTURN") {
                turnSignals = 3;
                if (this.uturnBraking) {
                    if (Math.abs(this.car.v) <= 0.40) {
                        this.uturnBraking = false;
                        this.lockedUturnPt = { x: this.car.x, z: this.car.z };
                    } else {
                        desiredDir = 0;
                        rawSteer = 0;
                        wantBrake = true;
                        rawThr = -Math.sign(this.car.v) * 1.0;
                        this.mpcBestTraj = [];
                    }
                }
                if (!this.uturnBraking) {
                    this.uturnTimer += dt;
                    this.mpcGearHoldT += dt;
                    if (Math.abs(this.car.v) < 0.7) this.mpcStallT += dt;
                    else this.mpcStallT = 0;

                    const currErrDeg = Math.abs((wrapRad(this.lockedUturnYaw - this.ekf.yaw) * 180) / Math.PI);
                    if ((currErrDeg < 35.0 || Math.abs(pp.alphaDeg) < 40.0) && frontMin > 4.0) {
                        this.autoState = "LANE_FOLLOW";
                        this.turnCooldownT = 0.65;
                        this.mpcBestTraj = [];
                        this.computeAStarRoute();
                        rawSteer = pp.steerRad;
                        wantSpeed = 4.8;
                        rawThr = 0.40;
                        desiredDir = 1;
                    } else if (this.uturnTimer > 4.5 && rearMin > 2.4) {
                        this.turnDirSign = leftClear > rightClear ? -1 : 1;
                        this.recoverTargetYaw = this.lockedUturnYaw;
                        this.reverseArcPts = this._buildTurnArc(this.lockedUturnYaw, this.turnDirSign, true);
                        this.autoState = "REVERSE_RECOVER";
                        this.recoverTimer = 1.65;
                        this.uturnTimer = 0;
                        wantBrake = true;
                    } else {
                        const mpc = this._mpcRolloutUTurn(this.lockedUturnYaw, this.lockedUturnPt, frontMin, rearMin);
                        if (mpc.gear !== this.mpcPrevGear) {
                            this.mpcPrevGear = mpc.gear;
                            this.mpcGearHoldT = 0;
                            this.mpcStallT = 0;
                        }
                        desiredDir = mpc.gear;
                        this.mpcBestTraj = mpc.traj;

                        if (desiredDir * this.car.v < -0.35) {
                            rawSteer = 0;
                            wantBrake = true;
                            rawThr = desiredDir > 0 ? 1.0 : -1.0;
                        } else {
                            rawSteer = (mpc.steerDeg * Math.PI) / 180;
                            wantSpeed = mpc.gear > 0 ? 4.4 : 4.0;
                            const tgtV = mpc.gear > 0 ? 4.4 : -4.0;
                            rawThr = Math.max(-0.85, Math.min(0.95, (tgtV - this.car.v) * 0.65));
                        }
                    }
                }
            } else {
                this.autoState = "LANE_FOLLOW";
                this.mpcBestTraj = [];
                desiredDir = 1;
                if (this.car.v < -0.35) {
                    rawSteer = 0;
                    wantBrake = true;
                    rawThr = 1.0;
                } else {
                    // 1. Dynamic Swerve / Overtake around obstacles inside forward lane before hitting bumper!
                    let steerCmd = pp.steerRad + (pp.bypassing ? avoidSteer * 0.25 : avoidSteer);
                    const sideHasRoom = Math.max(frontLeftDiag, frontRightDiag) > 4.8;
                    if (!pp.bypassing && frontMin < 11.2 && avoidCount > 0 && sideHasRoom && distGoal > 5.0) {
                        const swerveW = Math.min(1.0, (11.2 - frontMin) / 6.2);
                        const clearSign = (frontRightDiag * 2.0 + rightClear * 0.05) >= (frontLeftDiag * 2.0 + leftClear * 0.05) ? 1 : -1;
                        steerCmd = pp.steerRad * (1.0 - 0.85 * swerveW) + (clearSign * 0.52) * swerveW;
                    } else if (!pp.bypassing && this.mapMode === "osm" && frontMin >= 11.5) {
                        // Corridor Road Centering only when ahead is clear (never fight crate swerve!)
                        const snap = this.snapToRoad(this.car.x, this.car.z);
                        const latErr = Math.hypot(this.car.x - snap.x, this.car.z - snap.z);
                        const halfW = (snap.roadWidth || 7.0) * 0.5;
                        if (latErr > halfW * 0.65 && Math.abs(pp.alphaDeg) < 60.0) {
                            const toCenterYaw = Math.atan2(snap.z - this.car.z, snap.x - this.car.x);
                            const centerErr = wrapRad(toCenterYaw - this.ekf.yaw);
                            steerCmd = steerCmd * 0.60 + centerErr * 0.45;
                        }
                    }

                    // 2. Diagonal fender shield from main_sim.py (stops corner clipping)
                    if (frontRightDiag < 2.3) steerCmd = Math.min(steerCmd, -0.42);
                    else if (frontLeftDiag < 2.3) steerCmd = Math.max(steerCmd, 0.42);
                    rawSteer = Math.max(-0.56, Math.min(0.56, steerCmd));

                    // 3. Steer-ratio corner speed scaling + AEB Dynamic Brake Carpet
                    const steerRatio = Math.abs(rawSteer) / 0.56;
                    const turnSlowdown = Math.max(0.38, 1.0 - 0.62 * steerRatio);
                    const maxSpd = this.faultLidarNoise ? 5.8 : 8.2;
                    wantSpeed = Math.min(maxSpd * pp.speedScale * turnSlowdown, Math.max(2.6, frontMin * 0.88, distGoal * 0.65));

                    if (aebAlert && frontMin < 3.4) {
                        wantBrake = true;
                        wantSpeed = 0;
                        rawThr = -0.85;
                    } else {
                        rawThr = Math.max(-0.8, Math.min(1.0, (wantSpeed - this.car.v) * 0.55));
                    }
                    turnSignals = (rawSteer < -0.14 ? 1 : 0) | (rawSteer > 0.14 ? 2 : 0);
                }
            }

            if (!isAdaptive) {
                this.estSteerCorr = 1.0;
                this.estSteerSign = 1.0;
                cmdSteer = rawSteer;
                cmdThrottle = rawThr;
                targetSpeedCmd = wantSpeed;
            } else {
                // D2Q9 Reafference Cortex Upper Supervisor
                const wrapDy = wrapRad(this.car.yaw - this.prevYaw);
                const hasYawEvidence = Math.abs(this.car.v) > 0.8 && Math.abs(this.predSteer) > 0.08 && Math.abs(wrapDy) > 0.0015;
                const expectedYawSign = Math.sign(this.car.v * this.predSteer);
                const actualYawSign = Math.sign(wrapDy);
                const observedPlantSign = (expectedYawSign === actualYawSign) ? 1.0 : -1.0;

                const expectedDriveV = this.vcu.currentDac >= VCU_CONST.DAC_DEADBAND_JUMP
                    ? ((this.vcu.currentDac - VCU_CONST.DAC_DEADBAND_JUMP) / (VCU_CONST.DAC_MAX_CLAMP - VCU_CONST.DAC_DEADBAND_JUMP)) * 9.2
                    : 0;
                const expectedAccel = (this.vcu.cmd === "W" && expectedDriveV > this.car.v + 0.5)
                    ? (expectedDriveV - this.car.v) * 4.2
                    : 0;
                const actualAccel = (this.car.v - this.prevV) / Math.max(1e-3, dt);
                const accelMismatch = (this.vcu.cmd === "W" && expectedAccel > 0.8)
                    ? Math.max(0, (expectedAccel - actualAccel) / expectedAccel) : 0;

                this.cortex.step({
                    hasYawEvidence: hasYawEvidence && expectedYawSign !== 0 && actualYawSign !== 0,
                    observedPlantSign,
                    accelMismatch,
                    cornerStall: (this.autoState === "MPC_UTURN" || this.autoState === "REVERSE_RECOVER")
                        ? 1.0 : Math.min(1.0, Math.abs(rawTurnAlphaDeg) / 90.0)
                });

                this.estSteerCorr = this.cortex.steerPolarityCorr;
                this.estSteerSign = this.cortex.steerSign;

                cmdSteer = Math.max(-0.56, Math.min(0.56, rawSteer * this.estSteerSign));
                cmdThrottle = Math.max(-0.95, Math.min(1.0, rawThr * this.cortex.throttleGain));
                targetSpeedCmd = wantSpeed * this.cortex.throttleGain;
            }

            if (wantBrake) {
                vcuCmd = "B";
                targetSpeedCmd = 0;
            } else {
                vcuCmd = desiredDir >= 0 ? "W" : "S";
            }
        }

        if (!this.goalReached && !this.hwEstop && this.autoState === "LANE_FOLLOW" && Math.abs(this.car.v) < 0.7) this.stuckTimer += dt;
        else this.stuckTimer = Math.max(0, this.stuckTimer - dt * 2.0);

        this.prevYaw = this.car.yaw;
        this.prevV = this.car.v;
        this.prevSteerCmd = cmdSteer;
        this.prevThrottleCmd = cmdThrottle;
        this.predSteer += (cmdSteer - this.predSteer) * Math.min(1.0, dt * 10.0);

        // Execute Bare-Metal STM32F407 VCU Mailbox (DAC deadband/slew + TIM4 stepper + TIM3 encoder)
        this.vcuHeartbeat = (this.vcuHeartbeat + 1) >>> 0;
        this.vcu.hwEstop = this.hwEstop;
        const speedNorm = Math.max(0.04, Math.min(1.0, targetSpeedCmd / 9.2));
        const rpmStep = Math.max(1, Math.min(50, Math.round(1 + speedNorm * 49)));
        const steerCmdSteps = Math.round((cmdSteer / VCU_CONST.MAX_STEER_RAD) * VCU_CONST.STEER_LIMIT_STEPS);

        const vcuOut = this.vcu.step(dt, {
            cmd: vcuCmd,
            rpmStep,
            steerCmdSteps,
            heartbeat: this.vcuHeartbeat,
            signals: turnSignals,
            vReal: this.car.v
        });

        // Mirror live WebSerial STM32 hardware telemetry & physically drive vehicle when extVcu is active!
        const extVcu = (this.controllerMode === "webserial" && externalCmd && externalCmd.hasVcu) ? externalCmd : null;
        this.vcuState = {
            cmd: this.hwEstop ? "B" : (extVcu ? (extVcu.estop ? "B" : (extVcu.dac >= VCU_CONST.DAC_DEADBAND_JUMP ? (extVcu.dir ? "S" : "W") : "B")) : vcuCmd),
            rpmStep,
            steerTargetSteps: steerCmdSteps,
            dac: extVcu ? extVcu.dac : vcuOut.dac,
            pa4Volts: extVcu ? (extVcu.dac / 65535.0) * 3.0 : vcuOut.pa4Volts,
            steerCurSteps: extVcu ? extVcu.steerCur : vcuOut.steerCurSteps,
            brakeCurSteps: extVcu ? extVcu.brakeCur : vcuOut.brakeCurSteps,
            encoderCount: extVcu ? extVcu.enc : vcuOut.encoderCount,
            hallPeriodUs: vcuOut.hallPeriodUs,
            estopActive: extVcu ? Boolean(extVcu.estop || this.hwEstop) : vcuOut.estopActive,
            brakeLampOn: extVcu ? (extVcu.dac < VCU_CONST.DAC_DEADBAND_JUMP || extVcu.brakeCur > 4100 || Boolean(extVcu.estop)) : (vcuOut.brakeLampOn || vcuCmd === "B"),
            signals: turnSignals
        };

        let activeDriveFrac = vcuOut.driveFrac;
        let activeSteerRad = vcuOut.steerRad;
        let activeBrakeNorm = vcuOut.brakeNorm;
        let activeDac = vcuOut.dac;
        if (extVcu) {
            const hwNorm = extVcu.dac >= VCU_CONST.DAC_DEADBAND_JUMP
                ? Math.min(1, (extVcu.dac - VCU_CONST.DAC_DEADBAND_JUMP) / (VCU_CONST.DAC_MAX_CLAMP - VCU_CONST.DAC_DEADBAND_JUMP))
                : 0;
            activeDriveFrac = extVcu.estop ? 0 : (extVcu.dir ? -hwNorm : hwNorm);
            activeSteerRad = Math.max(-VCU_CONST.MAX_STEER_RAD, Math.min(VCU_CONST.MAX_STEER_RAD, (extVcu.steerCur / VCU_CONST.STEER_LIMIT_STEPS) * VCU_CONST.MAX_STEER_RAD));
            const bSpan = VCU_CONST.BRAKE_MAX_STEPS - VCU_CONST.BRAKE_PRELOAD_STEPS;
            activeBrakeNorm = Math.max(0, Math.min(1, (extVcu.brakeCur - VCU_CONST.BRAKE_PRELOAD_STEPS) / Math.max(1, bSpan)));
            activeDac = extVcu.dac;
        }

        const effDriveFrac = activeDriveFrac * (this.faultThrottleDrop ? 0.35 : 1.0);
        const effSteer = activeSteerRad * (this.faultSteerFlip ? -1.0 : 1.0);

        const L = 2.6;
        if (this.hwEstop || this.goalReached || this.vcuState.cmd === "B" || activeDac < VCU_CONST.DAC_DEADBAND_JUMP) {
            const decel = (3.2 + activeBrakeNorm * 14.5) * dt;
            this.car.v = Math.abs(this.car.v) <= decel ? 0 : this.car.v - Math.sign(this.car.v) * decel;
        } else {
            const targetV = effDriveFrac * 9.2;
            const gain = (this.autoState === "MPC_UTURN") ? 5.8 : 4.2;
            this.car.v = Math.max(-5.2, Math.min(12.0, this.car.v + (targetV - this.car.v) * gain * dt));
        }

        if (this.uturnBraking && Math.abs(this.car.v) <= 0.15) this.car.v = 0;
        this.car.steer += (effSteer - this.car.steer) * Math.min(1.0, dt * 14.0);
        this.car.throttle = (this.vcuState.cmd === "B" || this.hwEstop) ? -1.0 : effDriveFrac;

        const nextX = this.car.x + Math.cos(this.car.yaw) * this.car.v * dt;
        const nextZ = this.car.z + Math.sin(this.car.yaw) * this.car.v * dt;
        const nextYaw = this.car.yaw + (this.car.v / L) * Math.tan(this.car.steer) * dt;

        if (!this.isPointBlocked(nextX, nextZ, 0.95)) {
            this.car.x = nextX;
            this.car.z = nextZ;
            this.car.yaw = nextYaw;
        } else {
            this.car.v = -this.car.v * 0.35;
            this.crashCount++;
        }

        // Real 5-state Extended Kalman Filter (TIM3 Encoder + Gyro + GPS Cut under Jam fault)
        const yawRateTrue = (this.car.v / L) * Math.tan(this.car.steer);
        this.ekfNav.predict(dt);
        this.ekfNav.updateImuAndEncoder(dt, yawRateTrue, vcuOut.encoderCount, this.faultLidarNoise);
        this.ekfNav.updateGps(this.car.x, this.car.z, this.car.yaw, !this.faultLidarNoise);
        this.ekf.x = this.ekfNav.X[0];
        this.ekf.z = this.ekfNav.X[1];
        this.ekf.yaw = this.ekfNav.X[2];
        this.ekf.sigma = this.ekfNav.sigma;
    }
}
