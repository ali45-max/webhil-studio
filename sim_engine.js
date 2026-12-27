// ============================================================================
// WebHIL Studio - Hybrid Driving Stack:
// Lower Layer: Ali Arpacı's Anti-Orbit Pure Pursuit + 3.5m Densified A* +
//              14-Candidate Kinematic MPC U-Turn (from stm32-autonomous-hil-sim)
// Upper Layer: 16x16 D2Q9 Wave / Phonon Reafference Cortex (Anomalies & Gains)
// ============================================================================

import { D2Q9Cortex } from "./d2q9_cortex.js?v=15";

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

        this.resetMission("city");
    }

    _initControlState() {
        this.controllerMode = this.controllerMode || "adaptive";
        this.faultSteerFlip = false;
        this.faultThrottleDrop = false;
        this.faultLidarNoise = false;

        this.cortex.reset();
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

        this.autoState = "LANE_FOLLOW"; // "LANE_FOLLOW" | "MPC_UTURN" | "PARKED"
        this.mpcPrevGear = 1;
        this.mpcGearHoldT = 0;
        this.mpcStallT = 0;
        this.lockedUturnYaw = this.car ? this.car.yaw : 0;
        this.lockedUturnPt = { x: this.car ? this.car.x : 0, z: this.car ? this.car.z : 0 };
        this.mpcBestTraj = [];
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
    }

    snapToRoad(x, z) {
        if (this.mapMode !== "osm" || this.roadEdges.length === 0) {
            return { x: Math.max(-36, Math.min(36, x)), z: Math.max(-36, Math.min(36, z)), nodeId: null };
        }
        let bestD = 1e9, bestPt = { x, z }, bestNodeId = null, streetName = "Urban Street";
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
            }
        }
        return { x: bestPt.x, z: bestPt.z, nodeId: bestNodeId, streetName };
    }

    setGoalAt(x, z) {
        const snapped = this.snapToRoad(x, z);
        this.parkGoal = { x: snapped.x, z: snapped.z, yaw: this.car.yaw };
        this.goalReached = false;
        this.computeAStarRoute();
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
                const mx = 0.5 * (curNd.x + nbNd.x), mz = 0.5 * (curNd.z + nbNd.z);
                let obsCost = 0;
                for (const o of this.dynamicObstacles) {
                    if (Math.hypot(mx - o.x, mz - o.z) < 4.0 || Math.hypot(nbNd.x - o.x, nbNd.z - o.z) < 3.6) {
                        obsCost = 450.0; // Reroute dynamically around blocked street!
                        break;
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
            if (dist < 4.5 || (dotFwd < -0.10 && dist < 11.5)) {
                this.waypoints.shift();
            } else {
                break;
            }
        }

        const lookahead = Math.max(4.5, Math.min(13.5, 4.2 + 0.65 * Math.abs(this.car.v))) * lookaheadScale;
        let targetPt = this.waypoints[this.waypoints.length - 1];
        for (const wp of this.waypoints) {
            if (Math.hypot(wp.x - this.car.x, wp.z - this.car.z) >= lookahead) {
                targetPt = wp;
                break;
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
        return { steerRad, speedScale, alphaDeg, targetYaw, reached: false };
    }

    /**
     * Exact 14-candidate kinematic MPC U-Turn rollout from main_sim.py
     */
    _mpcRolloutUTurn(goalYaw, refPt, frontCone, rearMin) {
        const steerCandidatesDeg = [-34, -24, -14, 0, 14, 24, 34];
        const gearCandidates = [1, -1];
        const horizonSteps = 6;
        const dtStep = 0.22;
        const L = 2.65;

        const currErrDeg = Math.abs((wrapRad(goalYaw - this.ekf.yaw) * 180) / Math.PI);
        const errSignedDeg = (wrapRad(goalYaw - this.ekf.yaw) * 180) / Math.PI;
        let bestScore = -1e12;
        let bestAction = null;
        let bestTraj = [];

        for (const gear of gearCandidates) {
            if (gear > 0 && frontCone < 2.2) continue;
            if (gear < 0 && rearMin < 2.2) continue;
            const vSim = gear > 0 ? 4.6 : -4.2;

            for (const steerDeg of steerCandidatesDeg) {
                if (Math.abs(steerDeg) < 5 && currErrDeg > 40) continue;
                let x = this.car.x, z = this.car.z, yaw = this.car.yaw;
                const tanD = Math.tan((steerDeg * Math.PI) / 180);
                const traj = [];
                let validSteps = 0;

                for (let k = 0; k < horizonSteps; k++) {
                    const yawRate = (vSim / L) * tanD;
                    yaw = wrapRad(yaw + yawRate * dtStep);
                    x += Math.cos(yaw) * vSim * dtStep;
                    z += Math.sin(yaw) * vSim * dtStep;
                    if (this.isPointBlocked(x, z, 0.90)) break;
                    validSteps++;
                    traj.push({ x, z });
                }
                if (validSteps < 2) continue;

                const endErrDeg = Math.abs((wrapRad(goalYaw - yaw) * 180) / Math.PI);
                const yawImprove = currErrDeg - endErrDeg;
                const distRef = refPt ? Math.hypot(x - refPt.x, z - refPt.z) : 0;
                const steerMag = Math.abs(steerDeg) / 34.0;

                let score = (yawImprove * 15.0) + (validSteps * 5.5) - (endErrDeg * 1.2) - (distRef * 0.20) + (steerMag * 10.0);
                if (gear === this.mpcPrevGear && this.mpcStallT < 0.45) score += 16.0;
                else if (gear !== this.mpcPrevGear && this.mpcStallT >= 0.45) score += 35.0;
                else if (this.mpcGearHoldT < 0.55 && this.mpcStallT < 0.45) score -= 22.0;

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

        // Extract front/rear LiDAR clearance + reactive close-obstacle nudge
        let avoidSteer = 0.0;
        let frontMin = 28.0;
        let rearMin = 28.0;
        let avoidCount = 0;
        for (let i = 0; i < 72; i++) {
            const normA = wrapRad((i * Math.PI * 2) / 72);
            const d = this.lidarRays[i];
            if (Math.abs(normA) < 0.34 && d < frontMin) frontMin = d;
            if (Math.abs(normA) > 2.65 && d < rearMin) rearMin = d;
            if (Math.abs(normA) < 0.72 && d < 7.2) {
                avoidSteer += (normA > 0 ? -1 : 1) * ((7.2 - d) / 7.2);
                avoidCount++;
            }
        }
        if (avoidCount > 0) avoidSteer = (avoidSteer / avoidCount) * 0.45;

        const isAdaptive = this.controllerMode === "adaptive";
        let cmdThrottle = 0, cmdSteer = 0;
        let rawTurnAlphaDeg = 0;

        if (this.controllerMode === "manual") {
            this.autoState = "MANUAL";
            this.mpcBestTraj = [];
            cmdThrottle = manualInput.throttle;
            cmdSteer = manualInput.steer;
        } else if (this.controllerMode === "webserial" && externalCmd) {
            this.autoState = "WEBSERIAL HIL";
            this.mpcBestTraj = [];
            cmdThrottle = externalCmd.throttle;
            cmdSteer = externalCmd.steer;
        } else if (this.goalReached) {
            this.mpcBestTraj = [];
            cmdThrottle = -0.3;
            cmdSteer = 0;
        } else {
            const pp = this._computePurePursuit(isAdaptive ? this.cortex.lookaheadScale : 1.0);
            rawTurnAlphaDeg = pp.alphaDeg;

            // Trigger Ali's 14-Candidate Kinematic MPC U-Turn when blocked or heading >105 deg off route
            if (this.autoState !== "MPC_UTURN") {
                const needUturn = (frontMin < 2.2) || (Math.abs(pp.alphaDeg) > 105.0 && frontMin < 11.0) || (this.stuckTimer > 0.65);
                if (needUturn) {
                    this.autoState = "MPC_UTURN";
                    const lookPt = this.waypoints[Math.min(this.waypoints.length - 1, 2)] || this.parkGoal;
                    this.lockedUturnYaw = Math.atan2(lookPt.z - this.car.z, lookPt.x - this.car.x);
                    this.lockedUturnPt = { x: this.car.x, z: this.car.z };
                    this.mpcPrevGear = rearMin > frontMin ? -1 : 1;
                    this.mpcGearHoldT = 0;
                    this.mpcStallT = 0;
                    this.stuckTimer = 0;
                }
            }

            let rawSteer = 0, rawThr = 0;
            if (this.autoState === "MPC_UTURN") {
                this.mpcGearHoldT += dt;
                if (Math.abs(this.car.v) < 0.7) this.mpcStallT += dt;
                else this.mpcStallT = 0;

                const currErrDeg = Math.abs((wrapRad(this.lockedUturnYaw - this.ekf.yaw) * 180) / Math.PI);
                if (currErrDeg < 26.0 && frontMin > 3.5) {
                    this.autoState = "LANE_FOLLOW";
                    this.mpcBestTraj = [];
                    this.computeAStarRoute();
                    rawSteer = pp.steerRad;
                    rawThr = 0.45;
                } else {
                    const mpc = this._mpcRolloutUTurn(this.lockedUturnYaw, this.lockedUturnPt, frontMin, rearMin);
                    if (mpc.gear !== this.mpcPrevGear) {
                        this.mpcPrevGear = mpc.gear;
                        this.mpcGearHoldT = 0;
                        this.mpcStallT = 0;
                    }
                    this.mpcBestTraj = mpc.traj;
                    rawSteer = (mpc.steerDeg * Math.PI) / 180;
                    const tgtV = mpc.gear > 0 ? 4.8 : -4.2;
                    rawThr = Math.max(-0.85, Math.min(0.95, (tgtV - this.car.v) * 0.65));
                }
            } else {
                this.autoState = "LANE_FOLLOW";
                this.mpcBestTraj = [];
                const maxSpd = this.mapMode === "osm" ? 9.5 : 10.5;
                const tgtSpeed = Math.min(maxSpd * pp.speedScale, Math.max(2.6, frontMin * 0.85, distGoal * 0.6));
                rawSteer = Math.max(-0.56, Math.min(0.56, pp.steerRad + avoidSteer));
                rawThr = Math.max(-0.8, Math.min(1.0, (tgtSpeed - this.car.v) * 0.50));
            }

            if (!isAdaptive) {
                // Classical PID / Pure kinematic stack without D2Q9 anomaly modulation
                this.estSteerCorr = 1.0;
                this.estSteerSign = 1.0;
                cmdSteer = rawSteer;
                cmdThrottle = rawThr;
            } else {
                // D2Q9 Reafference Cortex Upper Supervisor
                const wrapDy = wrapRad(this.car.yaw - this.prevYaw);
                const hasYawEvidence = Math.abs(this.car.v) > 0.8 && Math.abs(this.predSteer) > 0.08 && Math.abs(wrapDy) > 0.0015;
                const expectedYawSign = Math.sign(this.car.v * this.predSteer);
                const actualYawSign = Math.sign(wrapDy);
                const observedPlantSign = (expectedYawSign === actualYawSign) ? 1.0 : -1.0;

                const expectedAccel = this.prevThrottleCmd * 8.5 - this.car.v * 0.45;
                const actualAccel = (this.car.v - this.prevV) / Math.max(1e-3, dt);
                const accelMismatch = (this.prevThrottleCmd > 0.25 && expectedAccel > 0.5)
                    ? Math.max(0, (expectedAccel - actualAccel) / expectedAccel) : 0;

                this.cortex.step({
                    hasYawEvidence: hasYawEvidence && expectedYawSign !== 0 && actualYawSign !== 0,
                    observedPlantSign,
                    accelMismatch,
                    cornerStall: this.autoState === "MPC_UTURN" ? 1.0 : Math.min(1.0, Math.abs(rawTurnAlphaDeg) / 90.0)
                });

                this.estSteerCorr = this.cortex.steerPolarityCorr;
                this.estSteerSign = this.cortex.steerSign;

                cmdSteer = Math.max(-0.56, Math.min(0.56, rawSteer * this.estSteerSign));
                cmdThrottle = Math.max(-0.85, Math.min(1.0, rawThr * this.cortex.throttleGain));
            }
        }

        if (!this.goalReached && this.autoState !== "MPC_UTURN" && Math.abs(this.car.v) < 0.7) this.stuckTimer += dt;
        else this.stuckTimer = Math.max(0, this.stuckTimer - dt * 2.0);

        this.prevYaw = this.car.yaw;
        this.prevV = this.car.v;
        this.prevSteerCmd = cmdSteer;
        this.prevThrottleCmd = cmdThrottle;
        this.predSteer += (cmdSteer - this.predSteer) * Math.min(1.0, dt * 10.0);

        const effThrottle = cmdThrottle * (this.faultThrottleDrop ? 0.35 : 1.0);
        const effSteer = cmdSteer * (this.faultSteerFlip ? -1.0 : 1.0);

        const L = 2.6;
        const accel = effThrottle * 8.5 - this.car.v * 0.45;
        this.car.v = Math.max(-5.0, Math.min(14.0, this.car.v + accel * dt));
        if (this.goalReached && this.controllerMode !== "manual") this.car.v *= 0.85;
        this.car.steer += (effSteer - this.car.steer) * Math.min(1.0, dt * 10.0);
        this.car.throttle = effThrottle;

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

        const gpsNoise = this.faultLidarNoise ? 0.65 : 0.12;
        this.ekf.x += (this.car.x + (Math.random() - 0.5) * gpsNoise - this.ekf.x) * 0.35;
        this.ekf.z += (this.car.z + (Math.random() - 0.5) * gpsNoise - this.ekf.z) * 0.35;
        this.ekf.yaw = this.car.yaw;
        this.ekf.sigma = this.faultLidarNoise ? 1.85 : (0.45 + 0.04 * Math.abs(this.car.v));
    }
}
