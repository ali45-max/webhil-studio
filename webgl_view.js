// ============================================================================
// WebHIL Studio - Three.js PBR 3D Digital Twin Renderer
// Features:
// - Real Esri World Imagery Satellite Tiles locked mathematically to OSM ENU
// - Chaikin spline-smoothed continuous Miter/Bevel OSM roads (zero tears)
// - Merged PBR 3D extruded buildings with procedural architectural glass facades
//   and 2048x2048 directional soft shadow maps
// - Detailed 4-wheel steering Autonomous EV + spinning roof LiDAR puck
// - Selective UnrealBloomPass glow on 360-deg LiDAR, A* route & car optics
// ============================================================================

import * as THREE from "three";
import { mergeGeometries } from "three/addons/utils/BufferGeometryUtils.js";
import { EffectComposer } from "three/addons/postprocessing/EffectComposer.js";
import { RenderPass } from "three/addons/postprocessing/RenderPass.js";
import { UnrealBloomPass } from "three/addons/postprocessing/UnrealBloomPass.js";
import { OutputPass } from "three/addons/postprocessing/OutputPass.js";
import { latLonToENU } from "./osm_map.js?v=20";

const satTexCache = new Map();

function lon2tileX(lon, z) {
    return Math.floor(((lon + 180) / 360) * (1 << z));
}
function lat2tileY(lat, z) {
    const r = (lat * Math.PI) / 180;
    return Math.floor(((1 - Math.log(Math.tan(r) + 1 / Math.cos(r)) / Math.PI) / 2) * (1 << z));
}
function tileX2lon(tx, z) {
    return (tx / (1 << z)) * 360 - 180;
}
function tileY2lat(ty, z) {
    const n = Math.PI - (2 * Math.PI * ty) / (1 << z);
    return (180 / Math.PI) * Math.atan(0.5 * (Math.exp(n) - Math.exp(-n)));
}

function makeFacadeTexture() {
    const c = document.createElement("canvas");
    c.width = 512; c.height = 512;
    const ctx = c.getContext("2d");
    ctx.fillStyle = "#161f2e";
    ctx.fillRect(0, 0, 512, 512);

    const cols = 10, rows = 14;
    const cw = 512 / cols, rh = 512 / rows;
    for (let r = 0; r < rows; r++) {
        // Slim concrete floor slab band
        ctx.fillStyle = "#222e42";
        ctx.fillRect(0, r * rh, 512, 4);
        for (let k = 0; k < cols; k++) {
            const h = Math.abs(Math.sin((r + 1) * 23.7 + (k + 1) * 53.3));
            ctx.fillStyle = h > 0.82 ? "#5e8bb3" : (h > 0.48 ? "#223954" : "#121b29");
            ctx.fillRect(k * cw + 6, r * rh + 7, cw - 12, rh - 11);
        }
    }
    const tex = new THREE.CanvasTexture(c);
    tex.wrapS = THREE.RepeatWrapping;
    tex.wrapT = THREE.RepeatWrapping;
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.anisotropy = 4;
    return tex;
}

/**
 * Chaikin corner-smoothing keeping junction endpoints locked exact.
 */
function smoothPolyline(pts) {
    if (pts.length <= 2) return pts;
    const out = [pts[0]];
    for (let i = 0; i < pts.length - 1; i++) {
        const a = pts[i], b = pts[i + 1];
        if (i > 0) out.push({ x: 0.75 * a.x + 0.25 * b.x, z: 0.75 * a.z + 0.25 * b.z });
        if (i < pts.length - 2) out.push({ x: 0.25 * a.x + 0.75 * b.x, z: 0.25 * a.z + 0.75 * b.z });
    }
    out.push(pts[pts.length - 1]);
    return out;
}

/**
 * Builds a single zero-tear mitered ribbon BufferGeometry from polyline pts.
 */
function buildMiterRibbonGeom(pts, hw, y = 0.02) {
    if (pts.length < 2) return null;
    const pos = [];
    const norm = [];
    const uv = [];
    const leftPts = [];
    const rightPts = [];
    let accLen = 0;
    const lens = [0];

    for (let i = 0; i < pts.length; i++) {
        if (i > 0) {
            accLen += Math.hypot(pts[i].x - pts[i - 1].x, pts[i].z - pts[i - 1].z);
            lens.push(accLen);
        }
        let tx = 0, tz = 0;
        if (i === 0) {
            tx = pts[1].x - pts[0].x; tz = pts[1].z - pts[0].z;
        } else if (i === pts.length - 1) {
            tx = pts[i].x - pts[i - 1].x; tz = pts[i].z - pts[i - 1].z;
        } else {
            const dx1 = pts[i].x - pts[i - 1].x, dz1 = pts[i].z - pts[i - 1].z;
            const l1 = Math.hypot(dx1, dz1) || 1;
            const dx2 = pts[i + 1].x - pts[i].x, dz2 = pts[i + 1].z - pts[i].z;
            const l2 = Math.hypot(dx2, dz2) || 1;
            tx = dx1 / l1 + dx2 / l2;
            tz = dz1 / l1 + dz2 / l2;
            if (Math.hypot(tx, tz) < 0.05) { tx = dx2 / l2; tz = dz2 / l2; }
        }
        const tl = Math.hypot(tx, tz) || 1;
        tx /= tl; tz /= tl;
        const nx = -tz, nz = tx;

        let miter = hw;
        if (i > 0 && i < pts.length - 1) {
            const dx1 = pts[i].x - pts[i - 1].x, dz1 = pts[i].z - pts[i - 1].z;
            const l1 = Math.hypot(dx1, dz1) || 1;
            const sx = -dz1 / l1, sz = dx1 / l1;
            const dot = nx * sx + nz * sz;
            miter = hw / Math.max(0.55, Math.abs(dot));
            miter = Math.min(hw * 1.65, miter);
        }
        leftPts.push({ x: pts[i].x + nx * miter, z: pts[i].z + nz * miter });
        rightPts.push({ x: pts[i].x - nx * miter, z: pts[i].z - nz * miter });
    }

    const pushV = (x, vy, z, u, v) => {
        pos.push(x, vy, z);
        norm.push(0, 1, 0);
        uv.push(u, v);
    };

    for (let i = 0; i < pts.length - 1; i++) {
        const l0 = leftPts[i], r0 = rightPts[i];
        const l1 = leftPts[i + 1], r1 = rightPts[i + 1];
        const u0 = lens[i] * 0.1, u1 = lens[i + 1] * 0.1;
        // Upward (+Y) CCW winding so front-face culling renders cleanly!
        pushV(l0.x, y, l0.z, 0, u0);
        pushV(l1.x, y, l1.z, 0, u1);
        pushV(r1.x, y, r1.z, 1, u1);
        pushV(l0.x, y, l0.z, 0, u0);
        pushV(r1.x, y, r1.z, 1, u1);
        pushV(r0.x, y, r0.z, 1, u0);
    }

    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
    g.setAttribute("normal", new THREE.Float32BufferAttribute(norm, 3));
    g.setAttribute("uv", new THREE.Float32BufferAttribute(uv, 2));
    return g;
}

export class WebGL3DView {
    constructor(canvas) {
        this.canvas = canvas;
        this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: "high-performance" });
        this.renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
        this.renderer.shadowMap.enabled = true;
        this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
        this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
        this.renderer.toneMappingExposure = 1.1;

        this.scene = new THREE.Scene();
        this.scene.background = new THREE.Color(0x070b12);
        this.scene.fog = new THREE.FogExp2(0x070b12, 0.0042);

        this.camera = new THREE.PerspectiveCamera(48, 16 / 9, 0.5, 650);
        this.camYaw = 0.72;
        this.camPitch = 0.58;
        this.camDist = 44.0;
        this.baseMapMode = "vector"; // "vector" (Clean OSM Parks/Water/Footways) | "sat" (Esri Z=18) | "cad" (Grid)

        // Ambient hemisphere + Soft Shadow Sun Light
        this.hemi = new THREE.HemisphereLight(0xa5cdf8, 0x1e293b, 1.15);
        this.scene.add(this.hemi);

        this.sun = new THREE.DirectionalLight(0xfff1dc, 2.15);
        this.sun.castShadow = true;
        this.sun.shadow.mapSize.set(2048, 2048);
        this.sun.shadow.camera.near = 10;
        this.sun.shadow.camera.far = 360;
        const d = 105;
        this.sun.shadow.camera.left = -d;
        this.sun.shadow.camera.right = d;
        this.sun.shadow.camera.top = d;
        this.sun.shadow.camera.bottom = -d;
        this.sun.shadow.bias = -0.0005;
        this.scene.add(this.sun);
        this.scene.add(this.sun.target);

        // Groups
        this.satGroup = new THREE.Group();
        this.staticGroup = new THREE.Group();
        this.dynObsGroup = new THREE.Group();
        this.scene.add(this.satGroup, this.staticGroup, this.dynObsGroup);

        // Shared Materials
        this.facadeTex = makeFacadeTexture();
        this.roofMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.78, metalness: 0.15 });
        this.wallMat = new THREE.MeshStandardMaterial({
            color: 0xb8cde8, map: this.facadeTex, roughness: 0.48, metalness: 0.25
        });
        this.curbMat = new THREE.MeshStandardMaterial({
            color: 0x264b6e, roughness: 0.85, metalness: 0.05, depthWrite: false, side: THREE.DoubleSide
        });
        this.asphaltMat = new THREE.MeshStandardMaterial({
            color: 0x161e2b, roughness: 0.84, metalness: 0.08, depthWrite: false, side: THREE.DoubleSide
        });
        this.dashMat = new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.65, depthWrite: false, side: THREE.DoubleSide });
        this.footMat = new THREE.MeshStandardMaterial({ color: 0x1a2638, roughness: 0.9, depthWrite: false, side: THREE.DoubleSide });
        this.greenMat = new THREE.MeshStandardMaterial({ color: 0x0f2620, roughness: 0.95, depthWrite: false, side: THREE.DoubleSide });
        this.waterMat = new THREE.MeshStandardMaterial({ color: 0x0b223d, roughness: 0.35, metalness: 0.25, depthWrite: false, side: THREE.DoubleSide });
        this.plazaMat = new THREE.MeshStandardMaterial({ color: 0x101724, roughness: 0.92, depthWrite: false, side: THREE.DoubleSide });
        this.crateMat = new THREE.MeshStandardMaterial({
            color: 0xf97316, emissive: 0x7c2d12, emissiveIntensity: 0.45, roughness: 0.45
        });

        this._buildCarModel();
        this._buildDynamicLines();

        this.texLoader = new THREE.TextureLoader();
        this.texLoader.setCrossOrigin("anonymous");
        this.cachedMapVersion = -1;
        this.cachedSatKey = "";
        this.lastW = 0; this.lastH = 0;

        // Postprocessing UnrealBloom
        this.composer = null;
        this.bloomPass = null;
        try {
            const w = canvas.clientWidth || 1280, h = canvas.clientHeight || 720;
            this.composer = new EffectComposer(this.renderer);
            this.composer.addPass(new RenderPass(this.scene, this.camera));
            this.bloomPass = new UnrealBloomPass(new THREE.Vector2(w, h), 0.34, 0.42, 0.78);
            this.composer.addPass(this.bloomPass);
            this.composer.addPass(new OutputPass());
        } catch {
            this.composer = null;
        }
    }

    _buildCarModel() {
        // Exact Three.js port of Ali Arpacı's signature VCU vehicle from stm32-autonomous-hil-sim/main_sim.py
        this.carGroup = new THREE.Group();
        const modelRoot = new THREE.Group();
        modelRoot.scale.setScalar(0.86); // Proportion-locked to narrow European/Istanbul alleys

        const pinkMain  = new THREE.MeshStandardMaterial({ color: 0xee5caa, roughness: 0.28, metalness: 0.55 });
        const pinkDark  = new THREE.MeshStandardMaterial({ color: 0xcd448e, roughness: 0.35, metalness: 0.45 });
        const pinkLight = new THREE.MeshStandardMaterial({ color: 0xfc84c4, roughness: 0.24, metalness: 0.60 });
        const glassMat  = new THREE.MeshStandardMaterial({ color: 0x1c2430, roughness: 0.12, metalness: 0.88 });
        const stripeBlk = new THREE.MeshStandardMaterial({ color: 0x14161a, roughness: 0.55, metalness: 0.20 });
        const doorWhite = new THREE.MeshStandardMaterial({ color: 0xf8fafc, roughness: 0.40 });
        const redTrim   = new THREE.MeshStandardMaterial({ color: 0xdc2828, roughness: 0.35 });
        const wheelMat  = new THREE.MeshStandardMaterial({ color: 0x16181c, roughness: 0.82 });
        this.headMat    = new THREE.MeshBasicMaterial({ color: 0xffffff });
        this.brakeMat   = new THREE.MeshBasicMaterial({ color: 0x7a1212 });
        this.revMat     = new THREE.MeshBasicMaterial({ color: 0x2a2c34 });
        this.sigLMat    = new THREE.MeshBasicMaterial({ color: 0x4b3208 });
        this.sigRMat    = new THREE.MeshBasicMaterial({ color: 0x4b3208 });
        this.modeLedMat = new THREE.MeshBasicMaterial({ color: 0x22e3d0 });

        const boxUnit = new THREE.BoxGeometry(1, 1, 1);
        const addPart = (ux, uy, uz, sx, sy, sz, mat, rxDeg = 0, ryDeg = 0) => {
            const m = new THREE.Mesh(boxUnit, mat);
            m.position.set(uz, uy, ux);
            m.scale.set(sz, sy, sx);
            if (rxDeg) m.rotation.z = -(rxDeg * Math.PI) / 180;
            if (ryDeg) m.rotation.y = -(ryDeg * Math.PI) / 180;
            m.castShadow = true;
            m.receiveShadow = true;
            modelRoot.add(m);
            return m;
        };

        // Main lower tub, splitter, nose aero, sloped hood & hood race stripe
        addPart(0, 0.36, 0.0,  2.05, 0.34, 4.35, pinkMain);
        addPart(0, 0.22, 0.1,  2.12, 0.16, 4.10, pinkDark);
        addPart(0, 0.42, 2.15, 1.88, 0.34, 0.65, pinkMain, 14);
        addPart(0, 0.30, 2.38, 1.62, 0.24, 0.35, pinkDark, 28);
        addPart(0, 0.56, 1.55, 1.92, 0.30, 1.35, pinkMain, 9);
        addPart(0, 0.69, 1.48, 0.76, 0.04, 1.25, stripeBlk, 9);
        for (const sx of [-0.20, 0.0, 0.20]) {
            addPart(sx, 0.715, 1.48, 0.07, 0.02, 1.22, pinkLight, 9);
        }
        // Flared fenders & quarter panels
        for (const fx of [-0.86, 0.86]) {
            addPart(fx, 0.64,  1.35, 0.46, 0.34, 1.25, pinkLight);
            addPart(fx, 0.52,  1.35, 0.50, 0.22, 1.35, pinkMain);
            addPart(fx, 0.62, -1.30, 0.48, 0.62, 1.45, pinkMain);
        }
        // Cabin, slanted windshield, roof cap & fastback slope
        addPart(0, 1.05, -0.35, 1.46, 0.62, 1.65, pinkMain);
        addPart(0, 1.36, -0.35, 1.28, 0.14, 1.45, pinkLight);
        addPart(0, 1.02,  0.68, 1.32, 0.78, 0.10, glassMat, -42);
        addPart(0, 0.96, -1.48, 1.40, 0.52, 1.25, pinkMain, 28);
        // Side racing badges
        for (const side of [-1, 1]) {
            addPart(side * 1.04, 0.56, -0.25, 0.04, 0.34, 0.95, doorWhite);
            addPart(side * 1.05, 0.62, -0.10, 0.03, 0.08, 0.35, redTrim);
        }
        // Roof mode status lightbar + Spinning 360° LiDAR Mast (main_sim.py signature!)
        addPart(0, 1.45, -0.70, 0.92, 0.06, 0.10, this.modeLedMat);
        addPart(0, 1.62, -0.15, 0.34, 0.42, 0.34, redTrim);
        this.lidarTurret = new THREE.Group();
        this.lidarTurret.position.set(-0.15, 1.88, 0);
        const cap = new THREE.Mesh(new THREE.BoxGeometry(0.38, 0.08, 0.38), stripeBlk);
        const scanner = new THREE.Mesh(
            new THREE.CylinderGeometry(0.18, 0.18, 0.14, 16),
            new THREE.MeshBasicMaterial({ color: 0x00eb82 })
        );
        scanner.position.y = 0.09;
        this.lidarTurret.add(cap, scanner);
        modelRoot.add(this.lidarTurret);

        // Angled dual headlights, brake taillights, reverse lamp & 4 corner indicators (main_sim.py)
        addPart(-0.68, 0.52, 2.28, 0.36, 0.12, 0.08, this.headMat, 0, -18);
        addPart( 0.68, 0.52, 2.28, 0.36, 0.12, 0.08, this.headMat, 0,  18);
        addPart(-0.65, 0.62, -2.18, 0.42, 0.18, 0.08, this.brakeMat);
        addPart( 0.65, 0.62, -2.18, 0.42, 0.18, 0.08, this.brakeMat);
        addPart( 0.0,  0.55, -2.18, 0.44, 0.12, 0.08, this.revMat);
        addPart(-0.98, 0.48,  2.05, 0.12, 0.16, 0.20, this.sigLMat);
        addPart(-0.98, 0.55, -2.05, 0.12, 0.16, 0.20, this.sigLMat);
        addPart( 0.98, 0.48,  2.05, 0.12, 0.16, 0.20, this.sigRMat);
        addPart( 0.98, 0.55, -2.05, 0.12, 0.16, 0.20, this.sigRMat);

        // 4 Steerable & Spinning Wheels
        this.wheels = [];
        const wheelGeo = new THREE.CylinderGeometry(0.38, 0.38, 0.28, 16);
        wheelGeo.rotateX(Math.PI * 0.5);
        const wheelSpecs = [
            { x:  1.35, z: -1.02, front: true },
            { x:  1.35, z:  1.02, front: true },
            { x: -1.35, z: -1.02, front: false },
            { x: -1.35, z:  1.02, front: false }
        ];
        for (const ws of wheelSpecs) {
            const pivot = new THREE.Group();
            pivot.position.set(ws.x, 0.38, ws.z);
            const mesh = new THREE.Mesh(wheelGeo, wheelMat);
            mesh.castShadow = true;
            pivot.add(mesh);
            modelRoot.add(pivot);
            this.wheels.push({ pivot, mesh, front: ws.front });
        }

        this.carGroup.add(modelRoot);
        this.scene.add(this.carGroup);
    }

    _buildDynamicLines() {
        // Preallocated BufferGeometries for LiDAR rays, A* ribbon, EKF ellipse, Goal beacon
        this.lidarPos = new Float32Array(72 * 6);
        this.lidarCols = new Float32Array(72 * 6);
        const lGeo = new THREE.BufferGeometry();
        lGeo.setAttribute("position", new THREE.BufferAttribute(this.lidarPos, 3));
        lGeo.setAttribute("color", new THREE.BufferAttribute(this.lidarCols, 3));
        this.lidarLines = new THREE.LineSegments(
            lGeo,
            new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.72 })
        );
        this.lidarLines.frustumCulled = false;
        this.scene.add(this.lidarLines);

        // EKF Circle
        const ekfPts = [];
        for (let i = 0; i <= 32; i++) {
            const a = (i * Math.PI * 2) / 32;
            ekfPts.push(new THREE.Vector3(Math.cos(a), 0.14, Math.sin(a)));
        }
        this.ekfMat = new THREE.LineBasicMaterial({ color: 0x38bdf8 });
        this.ekfRing = new THREE.Line(new THREE.BufferGeometry().setFromPoints(ekfPts), this.ekfMat);
        this.scene.add(this.ekfRing);

        // Glowing Target Beacon
        this.goalGroup = new THREE.Group();
        const gRing = new THREE.Mesh(
            new THREE.RingGeometry(1.9, 2.35, 32),
            new THREE.MeshBasicMaterial({ color: 0x10b981, side: THREE.DoubleSide })
        );
        gRing.rotation.x = -Math.PI * 0.5;
        gRing.position.y = 0.09;
        const gBeam = new THREE.Mesh(
            new THREE.CylinderGeometry(0.10, 0.25, 9.0, 12),
            new THREE.MeshBasicMaterial({ color: 0x34d399, transparent: true, opacity: 0.65 })
        );
        gBeam.position.y = 4.5;
        this.goalGroup.add(gRing, gBeam);
        this.scene.add(this.goalGroup);

        // Preallocated A* Path Line (setDrawRange avoids BufferAttribute resizing crash!)
        this.maxPathPts = 512;
        this.pathPos = new Float32Array(this.maxPathPts * 3);
        this.pathGeom = new THREE.BufferGeometry();
        this.pathGeom.setAttribute("position", new THREE.BufferAttribute(this.pathPos, 3));
        this.pathGeom.setDrawRange(0, 0);
        this.pathLine = new THREE.Line(
            this.pathGeom,
            new THREE.LineBasicMaterial({ color: 0x22e3d0 })
        );
        this.pathLine.frustumCulled = false;
        this.scene.add(this.pathLine);

        // Preallocated MPC Kinematic Rollout Arc (amber horizon trace during U-turns)
        this.mpcPos = new Float32Array(24 * 3);
        this.mpcGeom = new THREE.BufferGeometry();
        this.mpcGeom.setAttribute("position", new THREE.BufferAttribute(this.mpcPos, 3));
        this.mpcGeom.setDrawRange(0, 0);
        this.mpcLine = new THREE.Line(
            this.mpcGeom,
            new THREE.LineBasicMaterial({ color: 0xff9d3b })
        );
        this.mpcLine.frustumCulled = false;
        this.scene.add(this.mpcLine);
    }

    setBaseMapMode(mode) {
        this.baseMapMode = mode;
        this.cachedSatKey = "";
        this.cachedMapVersion = -1; // Rebuild tiles & ground cleanliness next frame
    }

    _updateSatelliteTiles(world) {
        if (world.mapMode !== "osm" || !world.osmRegion || this.baseMapMode !== "sat") {
            this.satGroup.clear();
            this.cachedSatKey = "";
            return;
        }
        const { lat, lon } = world.osmRegion;
        const key = `sat:${lat.toFixed(4)},${lon.toFixed(4)}`;
        if (this.cachedSatKey === key) return;
        this.cachedSatKey = key;
        this.satGroup.clear();

        // Pure Esri World Imagery Z=18 (5x5 grid = ~575m real HD aerial imagery, zero API-key watermark)
        const Z = 18;
        const span = 2;
        const cx = lon2tileX(lon, Z);
        const cy = lat2tileY(lat, Z);

        for (let dx = -span; dx <= span; dx++) {
            for (let dy = -span; dy <= span; dy++) {
                const tx = cx + dx, ty = cy + dy;
                const latN = tileY2lat(ty, Z), lonW = tileX2lon(tx, Z);
                const latS = tileY2lat(ty + 1, Z), lonE = tileX2lon(tx + 1, Z);
                const pNW = latLonToENU(latN, lonW, lat, lon);
                const pSE = latLonToENU(latS, lonE, lat, lon);
                const tw = Math.abs(pSE.x - pNW.x);
                const th = Math.abs(pSE.z - pNW.z);

                const url = `https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/${Z}/${ty}/${tx}`;
                let tex = satTexCache.get(url);
                if (!tex) {
                    tex = this.texLoader.load(url);
                    tex.colorSpace = THREE.SRGBColorSpace;
                    tex.anisotropy = 4;
                    satTexCache.set(url, tex);
                }
                const tileMesh = new THREE.Mesh(
                    new THREE.PlaneGeometry(tw, th),
                    new THREE.MeshStandardMaterial({
                        map: tex,
                        color: 0xb4c8de,
                        roughness: 0.92,
                        metalness: 0.04
                    })
                );
                tileMesh.rotation.x = -Math.PI * 0.5;
                tileMesh.position.set((pNW.x + pSE.x) * 0.5, -0.02, (pNW.z + pSE.z) * 0.5);
                tileMesh.receiveShadow = true;
                this.satGroup.add(tileMesh);
            }
        }
        this.satGroup.visible = true;
    }

    rebuildStaticCache(world) {
        this.staticGroup.clear();
        const bound = world.mapMode === "osm" ? 310 : 48;

        // Ground shadow receiver slab
        const ground = new THREE.Mesh(
            new THREE.PlaneGeometry(bound * 2.5, bound * 2.5),
            new THREE.MeshStandardMaterial({ color: 0x090e17, roughness: 0.95 })
        );
        ground.rotation.x = -Math.PI * 0.5;
        ground.position.y = -0.06;
        ground.receiveShadow = true;
        this.staticGroup.add(ground);

        // Only draw CAD wireframe grid in Synthetic mode or explicit Clean CAD mode (never cut across real maps!)
        if (world.mapMode !== "osm" || this.baseMapMode === "cad") {
            const grid = new THREE.GridHelper(bound * 2, world.mapMode === "osm" ? 28 : 24, 0x28507d, 0x16253c);
            grid.position.y = -0.03;
            this.staticGroup.add(grid);
        }

        this._updateSatelliteTiles(world);

        // 0. Vector Landuse Zones (Water, Parks, Campus Plazas) & Footways from OSM
        if (world.mapMode === "osm" && world.osmRegion && this.baseMapMode === "vector") {
            const landBuckets = { plaza: [], green: [], water: [] };
            for (const lp of (world.osmRegion.landPolygons || [])) {
                const shp = new THREE.Shape();
                shp.moveTo(lp.pts[0].x, -lp.pts[0].z);
                for (let i = 1; i < lp.pts.length; i++) shp.lineTo(lp.pts[i].x, -lp.pts[i].z);
                shp.closePath();
                const g = new THREE.ShapeGeometry(shp);
                g.rotateX(-Math.PI * 0.5);
                const y = lp.kind === "water" ? -0.004 : (lp.kind === "green" ? -0.006 : -0.008);
                g.translate(0, y, 0);
                landBuckets[lp.kind].push(g.toNonIndexed());
            }
            if (landBuckets.plaza.length > 0) {
                const m = new THREE.Mesh(mergeGeometries(landBuckets.plaza, false), this.plazaMat);
                m.receiveShadow = true; this.staticGroup.add(m);
            }
            if (landBuckets.green.length > 0) {
                const m = new THREE.Mesh(mergeGeometries(landBuckets.green, false), this.greenMat);
                m.receiveShadow = true; this.staticGroup.add(m);
            }
            if (landBuckets.water.length > 0) {
                const m = new THREE.Mesh(mergeGeometries(landBuckets.water, false), this.waterMat);
                m.receiveShadow = true; this.staticGroup.add(m);
            }
            const footGeoms = [];
            for (const fp of (world.osmRegion.footPolylines || [])) {
                const fg = buildMiterRibbonGeom(fp, 0.9, 0.004);
                if (fg) footGeoms.push(fg);
            }
            if (footGeoms.length > 0) {
                const m = new THREE.Mesh(mergeGeometries(footGeoms, false), this.footMat);
                m.receiveShadow = true; this.staticGroup.add(m);
            }
        }

        // 1. Build Smooth Mitered Continuous Roads
        const curbGeoms = [];
        const roadGeoms = [];
        const dashGeoms = [];

        if (world.mapMode === "osm") {
            const sortedPolys = (world.roadPolylines || []).slice().sort((a, b) => a.width - b.width);
            const nodeJoints = new Map();

            for (const poly of sortedPolys) {
                const hw = Math.min(7.5, Math.max(2.5, poly.width * 0.40));
                const sm = smoothPolyline(poly.pts);

                const cg = buildMiterRibbonGeom(sm, hw + 0.42, 0.01);
                if (cg) curbGeoms.push(cg);

                const rg = buildMiterRibbonGeom(sm, hw, 0.02);
                if (rg) roadGeoms.push(rg);

                // Round intersection caps at polyline endpoints
                for (const pt of [sm[0], sm[sm.length - 1]]) {
                    const key = `${pt.x.toFixed(1)},${pt.z.toFixed(1)}`;
                    const prev = nodeJoints.get(key);
                    if (!prev || hw > prev.hw) nodeJoints.set(key, { x: pt.x, z: pt.z, hw });
                }

                // Crisp dashed lane centerpiece along interior segments
                for (let i = 0; i < sm.length - 1; i++) {
                    const a = sm[i], b = sm[i + 1];
                    const dx = b.x - a.x, dz = b.z - a.z;
                    const len = Math.hypot(dx, dz);
                    if (len < 3.5) continue;
                    const trim = Math.min(len * 0.25, hw * 0.55);
                    const ux = dx / len, uz = dz / len;
                    for (let t = trim; t + 2.2 < len - trim; t += 5.0) {
                        const dg = buildMiterRibbonGeom([
                            { x: a.x + ux * t, z: a.z + uz * t },
                            { x: a.x + ux * (t + 2.2), z: a.z + uz * (t + 2.2) }
                        ], 0.13, 0.035);
                        if (dg) dashGeoms.push(dg);
                    }
                }
            }

            for (const j of nodeJoints.values()) {
                const cc = new THREE.CircleGeometry(j.hw + 0.42, 16);
                cc.rotateX(-Math.PI * 0.5);
                cc.translate(j.x, 0.01, j.z);
                curbGeoms.push(cc.toNonIndexed());

                const rc = new THREE.CircleGeometry(j.hw, 16);
                rc.rotateX(-Math.PI * 0.5);
                rc.translate(j.x, 0.02, j.z);
                roadGeoms.push(rc.toNonIndexed());
            }
        } else {
            for (const r of world.roadGrid) {
                const h1 = buildMiterRibbonGeom([{ x: r, z: -44 }, { x: r, z: 44 }], 4.6, 0.01);
                const h2 = buildMiterRibbonGeom([{ x: -44, z: r }, { x: 44, z: r }], 4.6, 0.01);
                const a1 = buildMiterRibbonGeom([{ x: r, z: -44 }, { x: r, z: 44 }], 4.2, 0.02);
                const a2 = buildMiterRibbonGeom([{ x: -44, z: r }, { x: 44, z: r }], 4.2, 0.02);
                if (h1) curbGeoms.push(h1); if (h2) curbGeoms.push(h2);
                if (a1) roadGeoms.push(a1); if (a2) roadGeoms.push(a2);
            }
        }

        if (curbGeoms.length > 0) {
            const m = new THREE.Mesh(mergeGeometries(curbGeoms, false), this.curbMat);
            m.renderOrder = 1;
            this.staticGroup.add(m);
        }
        if (roadGeoms.length > 0) {
            const m = new THREE.Mesh(mergeGeometries(roadGeoms, false), this.asphaltMat);
            m.receiveShadow = true;
            m.renderOrder = 2;
            this.staticGroup.add(m);
        }
        if (dashGeoms.length > 0) {
            const m = new THREE.Mesh(mergeGeometries(dashGeoms, false), this.dashMat);
            m.renderOrder = 3;
            this.staticGroup.add(m);
        }

        // 2. Build Merged 3D Extruded Buildings (split roof & wall groups cleanly into 2 draw calls)
        const roofGeoms = [];
        const wallGeoms = [];
        for (const b of world.buildings) {
            let geom = null;
            if (b.pts && b.pts.length >= 3) {
                const shape = new THREE.Shape();
                shape.moveTo(b.pts[0].x, -b.pts[0].z);
                for (let i = 1; i < b.pts.length; i++) shape.lineTo(b.pts[i].x, -b.pts[i].z);
                shape.closePath();
                geom = new THREE.ExtrudeGeometry(shape, { depth: b.h, bevelEnabled: false });
                geom.rotateX(-Math.PI * 0.5);
            } else {
                const w = b.w || 12, d = b.d || 12, h = b.h || 10;
                const shape = new THREE.Shape();
                shape.moveTo(b.x - w * 0.5, -(b.z - d * 0.5));
                shape.lineTo(b.x + w * 0.5, -(b.z - d * 0.5));
                shape.lineTo(b.x + w * 0.5, -(b.z + d * 0.5));
                shape.lineTo(b.x - w * 0.5, -(b.z + d * 0.5));
                shape.closePath();
                geom = new THREE.ExtrudeGeometry(shape, { depth: h, bevelEnabled: false });
                geom.rotateX(-Math.PI * 0.5);
            }
            if (!geom) continue;
            const posAttr = geom.attributes.position;
            const nrmAttr = geom.attributes.normal;
            const uvAttr = geom.attributes.uv;
            if (!posAttr || !nrmAttr || !uvAttr) continue;

            for (const grp of geom.groups) {
                const s = grp.start, e = s + grp.count;
                const slice = new THREE.BufferGeometry();
                slice.setAttribute("position", new THREE.Float32BufferAttribute(posAttr.array.slice(s * 3, e * 3), 3));
                slice.setAttribute("normal", new THREE.Float32BufferAttribute(nrmAttr.array.slice(s * 3, e * 3), 3));
                const uvs = uvAttr.array.slice(s * 2, e * 2);
                if (grp.materialIndex === 1) {
                    for (let k = 0; k < uvs.length; k += 2) {
                        uvs[k] *= 0.045;
                        uvs[k + 1] *= 0.024;
                    }
                    slice.setAttribute("uv", new THREE.Float32BufferAttribute(uvs, 2));
                    wallGeoms.push(slice);
                } else {
                    slice.setAttribute("uv", new THREE.Float32BufferAttribute(uvs, 2));
                    roofGeoms.push(slice);
                }
            }
        }

        if (roofGeoms.length > 0) {
            const roofMesh = new THREE.Mesh(mergeGeometries(roofGeoms, false), this.roofMat);
            roofMesh.castShadow = true;
            roofMesh.receiveShadow = true;
            this.staticGroup.add(roofMesh);
        }
        if (wallGeoms.length > 0) {
            const wallMesh = new THREE.Mesh(mergeGeometries(wallGeoms, false), this.wallMat);
            wallMesh.castShadow = true;
            wallMesh.receiveShadow = true;
            this.staticGroup.add(wallMesh);
        }

        this.cachedMapVersion = world.mapVersion;
    }

    screenToGround(sx, sy) {
        const rect = this.canvas.getBoundingClientRect();
        const ndc = new THREE.Vector2(
            ((sx - rect.left) / rect.width) * 2 - 1,
            -((sy - rect.top) / rect.height) * 2 + 1
        );
        const raycaster = new THREE.Raycaster();
        raycaster.setFromCamera(ndc, this.camera);
        const plane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
        const hit = new THREE.Vector3();
        if (raycaster.ray.intersectPlane(plane, hit)) {
            return { x: hit.x, z: hit.z };
        }
        return null;
    }

    render(world) {
        const w = this.canvas.clientWidth || window.innerWidth;
        const h = this.canvas.clientHeight || window.innerHeight;
        if (w !== this.lastW || h !== this.lastH) {
            this.lastW = w; this.lastH = h;
            this.renderer.setSize(w, h, false);
            this.camera.aspect = w / Math.max(1, h);
            this.camera.updateProjectionMatrix();
            if (this.composer) this.composer.setSize(w, h);
            if (this.bloomPass) this.bloomPass.setSize(w, h);
        }

        if (this.cachedMapVersion !== world.mapVersion) {
            this.rebuildStaticCache(world);
        }

        // Smooth Orbital Chase Camera & Tracking Sun Shadow Frustum
        const cx = world.car.x, cz = world.car.z;
        const ex = cx + Math.cos(this.camYaw) * Math.cos(this.camPitch) * this.camDist;
        const ey = Math.sin(this.camPitch) * this.camDist + 3.2;
        const ez = cz + Math.sin(this.camYaw) * Math.cos(this.camPitch) * this.camDist;
        this.camera.position.set(ex, ey, ez);
        this.camera.lookAt(cx, 0.85, cz);

        this.sun.position.set(cx + 85, 130, cz + 65);
        this.sun.target.position.set(cx, 0, cz);
        this.sun.target.updateMatrixWorld();

        // Update Autonomous EV Pose, Mode Lightbar, VCU Brake/Reverse/Turn Signals, Wheels & LiDAR Puck
        this.carGroup.position.set(world.car.x, 0, world.car.z);
        this.carGroup.rotation.y = -world.car.yaw;
        const vcu = world.vcuState || {};
        this.modeLedMat.color.setHex(
            vcu.estopActive ? 0xff2b4f : (world.controllerMode === "adaptive" ? 0x22e3d0 : (world.controllerMode === "pid" ? 0xff9d3b : 0x60a5fa))
        );
        this.headMat.color.setHex((vcu.cmd === "W" || world.car.v > 0.25) ? 0xfff8d6 : 0x3b4252);
        this.brakeMat.color.setHex((vcu.brakeLampOn || world.car.throttle < -0.05) ? 0xff2b4f : 0x6e0f0f);
        this.revMat.color.setHex((world.car.v < -0.15 || vcu.cmd === "S") ? 0xffffff : 0x2a2c34);
        const flash = (Math.floor(world.missionTime * 4.5) % 2) === 0;
        const sig = vcu.signals || 0;
        this.sigLMat.color.setHex((flash && ((sig & 1) || vcu.estopActive)) ? 0xff9d1c : 0x4b3208);
        this.sigRMat.color.setHex((flash && ((sig & 2) || vcu.estopActive)) ? 0xff9d1c : 0x4b3208);
        this.lidarTurret.rotation.y += 0.16;
        for (const wh of this.wheels) {
            if (wh.front) wh.pivot.rotation.y = -world.car.steer;
            wh.mesh.rotation.z -= world.car.v * 0.045;
        }

        // Update Dynamic Crates
        while (this.dynObsGroup.children.length < world.dynamicObstacles.length) {
            const o = world.dynamicObstacles[this.dynObsGroup.children.length];
            const mesh = new THREE.Mesh(new THREE.BoxGeometry(o.w, o.h, o.d), this.crateMat);
            mesh.position.set(o.x, o.h * 0.5, o.z);
            mesh.castShadow = true;
            mesh.receiveShadow = true;
            this.dynObsGroup.add(mesh);
        }
        while (this.dynObsGroup.children.length > world.dynamicObstacles.length) {
            this.dynObsGroup.remove(this.dynObsGroup.children[this.dynObsGroup.children.length - 1]);
        }

        // Update Target Beacon & EKF Ellipse
        this.goalGroup.position.set(world.parkGoal.x, 0, world.parkGoal.z);
        this.ekfRing.position.set(world.ekf.x, 0, world.ekf.z);
        this.ekfRing.scale.setScalar(world.ekf.sigma);
        this.ekfMat.color.setHex((world.ekfNav && !world.ekfNav.gpsAvailable) || world.faultLidarNoise ? 0xff9d3b : 0x38bdf8);

        // Update A* Route without reallocating GPU buffer
        this.pathPos[0] = world.car.x;
        this.pathPos[1] = 0.24;
        this.pathPos[2] = world.car.z;
        let pCnt = 1;
        for (const wp of world.waypoints) {
            if (pCnt >= this.maxPathPts) break;
            const o = pCnt * 3;
            this.pathPos[o] = wp.x;
            this.pathPos[o + 1] = 0.24;
            this.pathPos[o + 2] = wp.z;
            pCnt++;
        }
        this.pathGeom.attributes.position.needsUpdate = true;
        this.pathGeom.setDrawRange(0, pCnt);

        // Update 14-Candidate MPC Predicted Trajectory Horizon
        if (world.mpcBestTraj && world.mpcBestTraj.length > 0) {
            this.mpcPos[0] = world.car.x;
            this.mpcPos[1] = 0.30;
            this.mpcPos[2] = world.car.z;
            let mCnt = 1;
            for (const mp of world.mpcBestTraj) {
                if (mCnt >= 24) break;
                const o = mCnt * 3;
                this.mpcPos[o] = mp.x;
                this.mpcPos[o + 1] = 0.30;
                this.mpcPos[o + 2] = mp.z;
                mCnt++;
            }
            this.mpcGeom.attributes.position.needsUpdate = true;
            this.mpcGeom.setDrawRange(0, mCnt);
        } else {
            this.mpcGeom.setDrawRange(0, 0);
        }

        // Update 360-deg LiDAR Scan Rays
        const hits = world.lidarHits;
        const nHits = Math.min(72, hits.length);
        for (let i = 0; i < nHits; i++) {
            const pt = hits[i];
            const o = i * 6;
            this.lidarPos[o] = world.car.x; this.lidarPos[o + 1] = 0.85; this.lidarPos[o + 2] = world.car.z;
            this.lidarPos[o + 3] = pt.x; this.lidarPos[o + 4] = 0.85; this.lidarPos[o + 5] = pt.z;
            const r = pt.hit ? 1.0 : 0.12, g = pt.hit ? 0.22 : 0.42, b = pt.hit ? 0.45 : 0.52;
            this.lidarCols[o] = r; this.lidarCols[o + 1] = g; this.lidarCols[o + 2] = b;
            this.lidarCols[o + 3] = r; this.lidarCols[o + 4] = g; this.lidarCols[o + 5] = b;
        }
        this.lidarLines.geometry.attributes.position.needsUpdate = true;
        this.lidarLines.geometry.attributes.color.needsUpdate = true;

        if (this.composer) this.composer.render();
        else this.renderer.render(this.scene, this.camera);
    }
}
