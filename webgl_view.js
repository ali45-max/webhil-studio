// ============================================================================
// WebHIL Studio - Zero-Dependency 3D WebGL2 Renderer (Grid + Live OSM 3D City)
// Features static VBO city caching, ear-clipped polygon building extrusion,
// wide 3D OSM road ribbons, 360-deg LiDAR rays, A* ribbon & EKF ring.
// ============================================================================

const VS_SRC = `#version 300 es
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aCol;
uniform mat4 uMVP;
out vec3 vCol;
void main() {
    vCol = aCol;
    gl_Position = uMVP * vec4(aPos, 1.0);
}`;

const FS_SRC = `#version 300 es
precision highp float;
in vec3 vCol;
out vec4 fragColor;
void main() {
    fragColor = vec4(vCol, 1.0);
}`;

function mat4Perspective(fovRad, aspect, near, far) {
    const f = 1.0 / Math.tan(fovRad * 0.5);
    const nf = 1.0 / (near - far);
    return new Float32Array([
        f / aspect, 0, 0, 0,
        0, f, 0, 0,
        0, 0, (far + near) * nf, -1,
        0, 0, 2 * far * near * nf, 0
    ]);
}

function mat4LookAt(eye, target, up) {
    let zx = eye[0] - target[0], zy = eye[1] - target[1], zz = eye[2] - target[2];
    let zl = 1 / Math.hypot(zx, zy, zz); zx *= zl; zy *= zl; zz *= zl;
    let xx = up[1] * zz - up[2] * zy, xy = up[2] * zx - up[0] * zz, xz = up[0] * zy - up[1] * zx;
    let xl = 1 / Math.hypot(xx, xy, xz); xx *= xl; xy *= xl; xz *= xl;
    let yx = zy * xz - zz * xy, yy = zz * xx - zx * xz, yz = zx * xy - zy * xx;
    return new Float32Array([
        xx, yx, zx, 0,
        xy, yy, zy, 0,
        xz, yz, zz, 0,
        -(xx * eye[0] + xy * eye[1] + xz * eye[2]),
        -(yx * eye[0] + yy * eye[1] + yz * eye[2]),
        -(zx * eye[0] + zy * eye[1] + zz * eye[2]),
        1
    ]);
}

function mat4Mul(a, b) {
    const o = new Float32Array(16);
    for (let r = 0; r < 4; r++) {
        for (let c = 0; c < 4; c++) {
            o[c * 4 + r] = a[r] * b[c * 4] + a[4 + r] * b[c * 4 + 1] + a[8 + r] * b[c * 4 + 2] + a[12 + r] * b[c * 4 + 3];
        }
    }
    return o;
}

// Simple 2D ear-clipping triangulator for concave/convex OSM building footprints
function triangulatePoly2D(pts) {
    if (pts.length < 3) return [];
    let area = 0;
    for (let i = 0; i < pts.length; i++) {
        const a = pts[i], b = pts[(i + 1) % pts.length];
        area += a.x * b.z - b.x * a.z;
    }
    const ordered = area >= 0 ? pts.slice() : pts.slice().reverse();
    const idxs = ordered.map((_, i) => i);
    const tris = [];

    const pointInTri = (p, a, b, c) => {
        const s1 = (p.x - b.x) * (a.z - b.z) - (a.x - b.x) * (p.z - b.z);
        const s2 = (p.x - c.x) * (b.z - c.z) - (b.x - c.x) * (p.z - c.z);
        const s3 = (p.x - a.x) * (c.z - a.z) - (c.x - a.x) * (p.z - a.z);
        return (s1 >= 0 && s2 >= 0 && s3 >= 0) || (s1 <= 0 && s2 <= 0 && s3 <= 0);
    };

    let guard = 0;
    while (idxs.length > 3 && guard++ < 512) {
        let clipped = false;
        for (let i = 0; i < idxs.length; i++) {
            const i0 = idxs[(i - 1 + idxs.length) % idxs.length];
            const i1 = idxs[i];
            const i2 = idxs[(i + 1) % idxs.length];
            const a = ordered[i0], b = ordered[i1], c = ordered[i2];
            const cross = (b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x);
            if (cross <= 1e-6) continue;
            let ear = true;
            for (let k = 0; k < idxs.length; k++) {
                const ik = idxs[k];
                if (ik === i0 || ik === i1 || ik === i2) continue;
                if (pointInTri(ordered[ik], a, b, c)) { ear = false; break; }
            }
            if (ear) {
                tris.push([a, b, c]);
                idxs.splice(i, 1);
                clipped = true;
                break;
            }
        }
        if (!clipped) break;
    }
    if (idxs.length === 3) {
        tris.push([ordered[idxs[0]], ordered[idxs[1]], ordered[idxs[2]]]);
    }
    return tris;
}

export class WebGL3DView {
    constructor(canvas) {
        this.canvas = canvas;
        const gl = canvas.getContext("webgl2", { antialias: true });
        if (!gl) throw new Error("WebGL2 unavailable");
        this.gl = gl;

        const comp = (type, src) => {
            const s = gl.createShader(type);
            gl.shaderSource(s, src);
            gl.compileShader(s);
            if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
            return s;
        };
        const prog = gl.createProgram();
        gl.attachShader(prog, comp(gl.VERTEX_SHADER, VS_SRC));
        gl.attachShader(prog, comp(gl.FRAGMENT_SHADER, FS_SRC));
        gl.linkProgram(prog);
        this.prog = prog;
        this.uMVP = gl.getUniformLocation(prog, "uMVP");

        this.vao = gl.createVertexArray();
        this.vbo = gl.createBuffer();
        this.staticTriVbo = gl.createBuffer();
        this.staticLineVbo = gl.createBuffer();
        this.staticTriCount = 0;
        this.staticLineCount = 0;
        this.cachedMapVersion = -1;

        this.camYaw = 0.72;
        this.camPitch = 0.65;
        this.camDist = 48.0;
        this.lastMVP = null;
    }

    pushBox(arr, cx, cy, cz, sx, sy, sz, colTop, colSide) {
        const x0 = cx - sx * 0.5, x1 = cx + sx * 0.5;
        const y0 = cy, y1 = cy + sy;
        const z0 = cz - sz * 0.5, z1 = cz + sz * 0.5;
        const tri = (a, b, c, col) => {
            arr.push(a[0], a[1], a[2], col[0], col[1], col[2],
                     b[0], b[1], b[2], col[0], col[1], col[2],
                     c[0], c[1], c[2], col[0], col[1], col[2]);
        };
        const quad = (p0, p1, p2, p3, col) => { tri(p0, p1, p2, col); tri(p0, p2, p3, col); };
        quad([x0, y1, z0], [x1, y1, z0], [x1, y1, z1], [x0, y1, z1], colTop);
        quad([x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1], colSide);
        quad([x1, y0, z0], [x0, y0, z0], [x0, y1, z0], [x1, y1, z0], colSide);
        quad([x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [x0, y1, z0], [colSide[0]*0.8, colSide[1]*0.8, colSide[2]*0.85]);
        quad([x1, y0, z1], [x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [colSide[0]*0.8, colSide[1]*0.8, colSide[2]*0.85]);
    }

    pushPolyBuilding(tris, lines, b) {
        const h = b.h;
        const pts = b.pts;
        const roofCol = [0.17, 0.23, 0.34];
        const edgeCol = [0.22, 0.45, 0.68];

        const roofTris = triangulatePoly2D(pts);
        for (const [a, c0, c1] of roofTris) {
            tris.push(
                a.x, h, a.z, roofCol[0], roofCol[1], roofCol[2],
                c0.x, h, c0.z, roofCol[0], roofCol[1], roofCol[2],
                c1.x, h, c1.z, roofCol[0], roofCol[1], roofCol[2]
            );
        }

        for (let i = 0; i < pts.length; i++) {
            const p0 = pts[i], p1 = pts[(i + 1) % pts.length];
            const dx = p1.x - p0.x, dz = p1.z - p0.z;
            const l = Math.hypot(dx, dz) || 1;
            const shade = 0.72 + 0.28 * Math.abs(dx / l);
            const wc = [0.10 * shade, 0.14 * shade, 0.22 * shade];
            tris.push(
                p0.x, 0, p0.z, wc[0], wc[1], wc[2],
                p1.x, 0, p1.z, wc[0], wc[1], wc[2],
                p1.x, h, p1.z, wc[0], wc[1], wc[2],
                p0.x, 0, p0.z, wc[0], wc[1], wc[2],
                p1.x, h, p1.z, wc[0], wc[1], wc[2],
                p0.x, h, p0.z, wc[0], wc[1], wc[2]
            );
            this.pushLine(lines, p0.x, h + 0.03, p0.z, p1.x, h + 0.03, p1.z, edgeCol);
        }
    }

    pushLine(lines, x0, y0, z0, x1, y1, z1, col) {
        lines.push(x0, y0, z0, col[0], col[1], col[2], x1, y1, z1, col[0], col[1], col[2]);
    }

    rebuildStaticCache(world) {
        const tris = [];
        const lines = [];
        const bound = world.mapMode === "osm" ? 240 : 48;

        this.pushBox(tris, 0, -0.35, 0, bound * 2, 0.35, bound * 2, [0.048, 0.064, 0.095], [0.035, 0.045, 0.072]);

        const step = world.mapMode === "osm" ? 20 : 4;
        for (let g = -bound; g <= bound; g += step) {
            this.pushLine(lines, g, 0.015, -bound, g, 0.015, bound, [0.085, 0.13, 0.21]);
            this.pushLine(lines, -bound, 0.015, g, bound, 0.015, g, [0.085, 0.13, 0.21]);
        }

        if (world.mapMode === "osm") {
            // Render real OpenStreetMap road ribbons + lane markings
            for (const e of world.roadEdges) {
                const dx = e.x2 - e.x1, dz = e.z2 - e.z1;
                const len = Math.hypot(dx, dz);
                if (len < 0.2) continue;
                const nx = -dz / len, nz = dx / len;
                const hw = Math.min(8.0, Math.max(2.6, e.width * 0.42));
                const roadY = 0.03;
                const roadCol = e.struct === "BRIDGE" ? [0.16, 0.20, 0.28] : [0.095, 0.125, 0.175];

                const p0 = [e.x1 + nx * hw, roadY, e.z1 + nz * hw];
                const p1 = [e.x1 - nx * hw, roadY, e.z1 - nz * hw];
                const p2 = [e.x2 - nx * hw, roadY, e.z2 - nz * hw];
                const p3 = [e.x2 + nx * hw, roadY, e.z2 + nz * hw];
                tris.push(
                    p0[0], p0[1], p0[2], roadCol[0], roadCol[1], roadCol[2],
                    p1[0], p1[1], p1[2], roadCol[0], roadCol[1], roadCol[2],
                    p2[0], p2[1], p2[2], roadCol[0], roadCol[1], roadCol[2],
                    p0[0], p0[1], p0[2], roadCol[0], roadCol[1], roadCol[2],
                    p2[0], p2[1], p2[2], roadCol[0], roadCol[1], roadCol[2],
                    p3[0], p3[1], p3[2], roadCol[0], roadCol[1], roadCol[2]
                );
                const lc = e.struct === "BRIDGE" ? [0.95, 0.65, 0.25] : [0.18, 0.48, 0.68];
                this.pushLine(lines, e.x1, 0.055, e.z1, e.x2, 0.055, e.z2, lc);
            }
            for (const b of world.buildings) {
                if (b.pts) this.pushPolyBuilding(tris, lines, b);
            }
        } else {
            for (const r of world.roadGrid) {
                this.pushLine(lines, r, 0.04, -44, r, 0.04, 44, [0.16, 0.45, 0.65]);
                this.pushLine(lines, -44, 0.04, r, 44, 0.04, r, [0.16, 0.45, 0.65]);
            }
            for (const b of world.buildings) {
                this.pushBox(tris, b.x, 0, b.z, b.w, b.h, b.d, [0.16, 0.22, 0.32], [0.10, 0.14, 0.22]);
                const x0 = b.x - b.w * 0.5, x1 = b.x + b.w * 0.5;
                const z0 = b.z - b.d * 0.5, z1 = b.z + b.d * 0.5;
                const ec = [0.22, 0.42, 0.62];
                this.pushLine(lines, x0, b.h + 0.02, z0, x1, b.h + 0.02, z0, ec);
                this.pushLine(lines, x1, b.h + 0.02, z0, x1, b.h + 0.02, z1, ec);
                this.pushLine(lines, x1, b.h + 0.02, z1, x0, b.h + 0.02, z1, ec);
                this.pushLine(lines, x0, b.h + 0.02, z1, x0, b.h + 0.02, z0, ec);
            }
        }

        const gl = this.gl;
        const triArr = new Float32Array(tris);
        gl.bindBuffer(gl.ARRAY_BUFFER, this.staticTriVbo);
        gl.bufferData(gl.ARRAY_BUFFER, triArr, gl.STATIC_DRAW);
        this.staticTriCount = triArr.length / 6;

        const lineArr = new Float32Array(lines);
        gl.bindBuffer(gl.ARRAY_BUFFER, this.staticLineVbo);
        gl.bufferData(gl.ARRAY_BUFFER, lineArr, gl.STATIC_DRAW);
        this.staticLineCount = lineArr.length / 6;

        this.cachedMapVersion = world.mapVersion;
    }

    screenToGround(sx, sy) {
        if (!this.lastMVP) return null;
        const rect = this.canvas.getBoundingClientRect();
        const nx = ((sx - rect.left) / rect.width) * 2 - 1;
        const ny = 1 - ((sy - rect.top) / rect.height) * 2;
        const m = this.lastMVP;
        const inv = new Float32Array(16);
        inv[0] = m[5]*m[10]*m[15]-m[5]*m[11]*m[14]-m[9]*m[6]*m[15]+m[9]*m[7]*m[14]+m[13]*m[6]*m[11]-m[13]*m[7]*m[10];
        inv[4] = -m[4]*m[10]*m[15]+m[4]*m[11]*m[14]+m[8]*m[6]*m[15]-m[8]*m[7]*m[14]-m[12]*m[6]*m[11]+m[12]*m[7]*m[10];
        inv[8] = m[4]*m[9]*m[15]-m[4]*m[11]*m[13]-m[8]*m[5]*m[15]+m[8]*m[7]*m[13]+m[12]*m[5]*m[11]-m[12]*m[7]*m[9];
        inv[12] = -m[4]*m[9]*m[14]+m[4]*m[10]*m[13]+m[8]*m[5]*m[14]-m[8]*m[6]*m[13]-m[12]*m[5]*m[10]+m[12]*m[6]*m[9];
        inv[1] = -m[1]*m[10]*m[15]+m[1]*m[11]*m[14]+m[9]*m[2]*m[15]-m[9]*m[3]*m[14]-m[13]*m[2]*m[11]+m[13]*m[3]*m[10];
        inv[5] = m[0]*m[10]*m[15]-m[0]*m[11]*m[14]-m[8]*m[2]*m[15]+m[8]*m[3]*m[14]+m[12]*m[2]*m[11]-m[12]*m[3]*m[10];
        inv[9] = -m[0]*m[9]*m[15]+m[0]*m[11]*m[13]+m[8]*m[1]*m[15]-m[8]*m[3]*m[13]-m[12]*m[1]*m[11]+m[12]*m[3]*m[9];
        inv[13] = m[0]*m[9]*m[14]-m[0]*m[10]*m[13]-m[8]*m[1]*m[14]+m[8]*m[2]*m[13]+m[12]*m[1]*m[10]-m[12]*m[2]*m[9];
        inv[2] = m[1]*m[6]*m[15]-m[1]*m[7]*m[14]-m[5]*m[2]*m[15]+m[5]*m[3]*m[14]+m[13]*m[2]*m[7]-m[13]*m[3]*m[6];
        inv[6] = -m[0]*m[6]*m[15]+m[0]*m[7]*m[14]+m[4]*m[2]*m[15]-m[4]*m[3]*m[14]-m[12]*m[2]*m[7]+m[12]*m[3]*m[6];
        inv[10] = m[0]*m[5]*m[15]-m[0]*m[7]*m[13]-m[4]*m[1]*m[15]+m[4]*m[3]*m[13]+m[12]*m[1]*m[7]-m[12]*m[3]*m[5];
        inv[14] = -m[0]*m[5]*m[14]+m[0]*m[6]*m[13]+m[4]*m[1]*m[14]-m[4]*m[2]*m[13]-m[12]*m[1]*m[6]+m[12]*m[2]*m[5];
        inv[3] = -m[1]*m[6]*m[11]+m[1]*m[7]*m[10]+m[5]*m[2]*m[11]-m[5]*m[3]*m[10]-m[9]*m[2]*m[7]+m[9]*m[3]*m[6];
        inv[7] = m[0]*m[6]*m[11]-m[0]*m[7]*m[10]-m[4]*m[2]*m[11]+m[4]*m[3]*m[10]+m[8]*m[2]*m[7]-m[8]*m[3]*m[6];
        inv[11] = -m[0]*m[5]*m[11]+m[0]*m[7]*m[9]+m[4]*m[1]*m[11]-m[4]*m[3]*m[9]-m[8]*m[1]*m[7]+m[8]*m[3]*m[5];
        inv[15] = m[0]*m[5]*m[10]-m[0]*m[6]*m[9]-m[4]*m[1]*m[10]+m[4]*m[2]*m[9]+m[8]*m[1]*m[6]-m[8]*m[2]*m[5];
        const det = m[0]*inv[0] + m[1]*inv[4] + m[2]*inv[8] + m[3]*inv[12];
        if (Math.abs(det) < 1e-8) return null;
        const unproj = (ndcZ) => {
            const x = inv[0]*nx + inv[4]*ny + inv[8]*ndcZ + inv[12];
            const y = inv[1]*nx + inv[5]*ny + inv[9]*ndcZ + inv[13];
            const z = inv[2]*nx + inv[6]*ny + inv[10]*ndcZ + inv[14];
            const w = inv[3]*nx + inv[7]*ny + inv[11]*ndcZ + inv[15];
            return [x / w, y / w, z / w];
        };
        const p0 = unproj(-1), p1 = unproj(1);
        const dy = p1[1] - p0[1];
        if (Math.abs(dy) < 1e-6) return null;
        const t = -p0[1] / dy;
        return { x: p0[0] + (p1[0] - p0[0]) * t, z: p0[2] + (p1[2] - p0[2]) * t };
    }

    render(world) {
        const gl = this.gl;
        if (this.cachedMapVersion !== world.mapVersion) {
            this.rebuildStaticCache(world);
        }

        const dpr = Math.min(2, window.devicePixelRatio || 1);
        const w = Math.floor(this.canvas.clientWidth * dpr);
        const h = Math.floor(this.canvas.clientHeight * dpr);
        if (this.canvas.width !== w || this.canvas.height !== h) {
            this.canvas.width = w;
            this.canvas.height = h;
        }
        gl.viewport(0, 0, w, h);
        gl.enable(gl.DEPTH_TEST);
        gl.clearColor(0.032, 0.042, 0.068, 1.0);
        gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

        const cx = world.car.x, cz = world.car.z;
        const ex = cx + Math.cos(this.camYaw) * Math.cos(this.camPitch) * this.camDist;
        const ey = Math.sin(this.camPitch) * this.camDist + 3.0;
        const ez = cz + Math.sin(this.camYaw) * Math.cos(this.camPitch) * this.camDist;

        const proj = mat4Perspective(0.75, w / Math.max(1, h), 0.5, 520.0);
        const view = mat4LookAt([ex, ey, ez], [cx, 0.8, cz], [0, 1, 0]);
        const mvp = mat4Mul(proj, view);
        this.lastMVP = mvp;

        gl.useProgram(this.prog);
        gl.uniformMatrix4fv(this.uMVP, false, mvp);
        gl.bindVertexArray(this.vao);

        const bindAttribs = (vbo) => {
            gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
            gl.enableVertexAttribArray(0);
            gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 24, 0);
            gl.enableVertexAttribArray(1);
            gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 24, 12);
        };

        // 1. Cached Static City Triangles & Roads
        bindAttribs(this.staticTriVbo);
        gl.drawArrays(gl.TRIANGLES, 0, this.staticTriCount);
        bindAttribs(this.staticLineVbo);
        gl.drawArrays(gl.LINES, 0, this.staticLineCount);

        // 2. Dynamic Entities (Crates, Target, A* Path, EKF Ellipse, LiDAR Rays, 3D Car)
        const tris = [];
        const lines = [];

        for (const o of world.dynamicObstacles) {
            this.pushBox(tris, o.x, 0, o.z, o.w, o.h, o.d, [0.95, 0.35, 0.20], [0.75, 0.20, 0.12]);
        }

        const pg = world.parkGoal;
        const gx = 2.8, gz = 2.8;
        this.pushLine(lines, pg.x - gx, 0.12, pg.z - gz, pg.x + gx, 0.12, pg.z - gz, [0.1, 0.95, 0.55]);
        this.pushLine(lines, pg.x + gx, 0.12, pg.z - gz, pg.x + gx, 0.12, pg.z + gz, [0.1, 0.95, 0.55]);
        this.pushLine(lines, pg.x + gx, 0.12, pg.z + gz, pg.x - gx, 0.12, pg.z + gz, [0.1, 0.95, 0.55]);
        this.pushLine(lines, pg.x - gx, 0.12, pg.z + gz, pg.x - gx, 0.12, pg.z - gz, [0.1, 0.95, 0.55]);
        this.pushLine(lines, pg.x, 0.12, pg.z, pg.x, 8.0, pg.z, [0.1, 0.95, 0.55]);

        let px = world.car.x, pz = world.car.z;
        for (const wp of world.waypoints) {
            this.pushLine(lines, px, 0.22, pz, wp.x, 0.22, wp.z, [0.15, 0.95, 0.85]);
            px = wp.x; pz = wp.z;
        }

        const segs = 24;
        const rSig = world.ekf.sigma;
        for (let i = 0; i < segs; i++) {
            const a0 = (i * Math.PI * 2) / segs, a1 = ((i + 1) * Math.PI * 2) / segs;
            this.pushLine(lines,
                world.ekf.x + Math.cos(a0) * rSig, 0.14, world.ekf.z + Math.sin(a0) * rSig,
                world.ekf.x + Math.cos(a1) * rSig, 0.14, world.ekf.z + Math.sin(a1) * rSig,
                world.faultLidarNoise ? [1.0, 0.45, 0.20] : [0.25, 0.85, 1.0]);
        }

        for (const h of world.lidarHits) {
            const col = h.hit ? [0.98, 0.28, 0.45] : [0.10, 0.36, 0.44];
            this.pushLine(lines, world.car.x, 0.72, world.car.z, h.x, 0.72, h.z, col);
        }

        const ca = Math.cos(world.car.yaw), sa = Math.sin(world.car.yaw);
        const rotBox = (lx, ly, lz, sx, sy, sz, colT, colS) => {
            const hw = sx * 0.5, hd = sz * 0.5;
            const pts = [
                [-hw, 0, -hd], [hw, 0, -hd], [hw, 0, hd], [-hw, 0, hd],
                [-hw, sy, -hd], [hw, sy, -hd], [hw, sy, hd], [-hw, sy, hd]
            ].map(([bx, by, bz]) => {
                const wx = world.car.x + (lx + bx) * ca - (lz + bz) * sa;
                const wz = world.car.z + (lx + bx) * sa + (lz + bz) * ca;
                return [wx, ly + by, wz];
            });
            const tri = (i, j, k, c) => {
                tris.push(pts[i][0], pts[i][1], pts[i][2], c[0], c[1], c[2],
                          pts[j][0], pts[j][1], pts[j][2], c[0], c[1], c[2],
                          pts[k][0], pts[k][1], pts[k][2], c[0], c[1], c[2]);
            };
            const q = (a, b, c, d, col) => { tri(a, b, c, col); tri(a, c, d, col); };
            q(4, 5, 6, 7, colT);
            q(0, 1, 5, 4, colS); q(2, 3, 7, 6, colS);
            q(1, 2, 6, 5, colS); q(3, 0, 4, 7, colS);
        };
        const bodyCol = world.controllerMode === "adaptive" ? [0.16, 0.90, 0.85]
                      : (world.controllerMode === "pid" ? [0.95, 0.58, 0.20] : [0.45, 0.72, 1.0]);
        rotBox(0, 0.25, 0, 3.2, 0.55, 1.7, bodyCol, [bodyCol[0]*0.6, bodyCol[1]*0.6, bodyCol[2]*0.7]);
        rotBox(-0.2, 0.80, 0, 1.7, 0.45, 1.35, [0.14, 0.18, 0.26], [0.09, 0.12, 0.18]);
        rotBox(-0.1, 1.25, 0, 0.45, 0.22, 0.45, [0.98, 0.25, 0.50], [0.7, 0.15, 0.35]);

        bindAttribs(this.vbo);
        const triArr = new Float32Array(tris);
        gl.bufferData(gl.ARRAY_BUFFER, triArr, gl.DYNAMIC_DRAW);
        gl.drawArrays(gl.TRIANGLES, 0, triArr.length / 6);

        const lineArr = new Float32Array(lines);
        gl.bufferData(gl.ARRAY_BUFFER, lineArr, gl.DYNAMIC_DRAW);
        gl.drawArrays(gl.LINES, 0, lineArr.length / 6);
    }
}
