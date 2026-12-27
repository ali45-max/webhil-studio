// ============================================================================
// WebHIL Studio - Hybrid OpenStreetMap + Overture Maps (Satellite AI) Engine
// Fetches live OSM road graphs + building footprints AND merges Microsoft/Google
// ML satellite-extracted buildings from Overture Maps PMTiles via HTTP Range!
// ============================================================================

import { PMTiles } from "pmtiles";
import { VectorTile } from "@mapbox/vector-tile";
import Pbf from "pbf";

export const OSM_PRESETS = {
    ortakoy:   { label: "Ortakoy, Istanbul",    lat: 41.0478, lon: 29.0273 },
    munich:    { label: "Isartor, Munich",      lat: 48.1349, lon: 11.5819 },
    gaziantep: { label: "Gaziantep Teknopark",  lat: 37.0378, lon: 37.3125 },
    tokyo:     { label: "Shibuya, Tokyo",       lat: 35.6595, lon: 139.7004 }
};

const OVERTURE_PMTILES_URL = "https://overturemaps-extras-us-west-2.s3.us-west-2.amazonaws.com/tiles/2026-12-16.0/buildings.pmtiles";
const overtureArchive = new PMTiles(OVERTURE_PMTILES_URL);

const ROAD_WIDTH_TABLE = {
    motorway: 16.0,
    trunk: 15.0,
    primary: 13.5,
    secondary: 12.0,
    tertiary: 10.5,
    unclassified: 9.5,
    residential: 9.0,
    living_street: 8.0,
    service: 7.0
};

const SMALL_BUILDINGS = new Set(["kiosk", "garage", "garages", "shed", "hut", "cabin", "roof", "carport", "greenhouse"]);
const HOUSE_BUILDINGS = new Set(["house", "detached", "semidetached_house", "bungalow", "villa", "terrace", "farm"]);
const LANDMARK_BUILDINGS = new Set(["church", "mosque", "cathedral", "chapel", "temple", "synagogue", "stadium", "train_station"]);
const IND_BUILDINGS = new Set(["industrial", "warehouse", "hangar", "supermarket", "retail", "manufacture"]);

const GREEN_LANDUSE = new Set(["grass", "forest", "meadow", "park", "garden", "recreation_ground", "village_green", "orchard"]);
const GREEN_LEISURE = new Set(["park", "garden", "pitch", "playground", "golf_course", "nature_reserve"]);
const FOOT_HIGHWAYS = new Set(["footway", "pedestrian", "path", "cycleway", "steps"]);

const tileCache = new Map();

export function latLonToENU(lat, lon, cLat, cLon) {
    const radLat = (cLat * Math.PI) / 180;
    return {
        x: (lon - cLon) * 111320.0 * Math.cos(radLat),
        z: -(lat - cLat) * 110540.0
    };
}

function lon2tileX(lon, z) {
    return Math.floor(((lon + 180) / 360) * (1 << z));
}
function lat2tileY(lat, z) {
    const r = (lat * Math.PI) / 180;
    return Math.floor(((1 - Math.log(Math.tan(r) + 1 / Math.cos(r)) / Math.PI) / 2) * (1 << z));
}

function signedPolyArea(pts) {
    let a = 0;
    for (let i = 0; i < pts.length; i++) {
        const p = pts[i], q = pts[(i + 1) % pts.length];
        a += p.x * q.z - q.x * p.z;
    }
    return Math.abs(a) * 0.5;
}

function estimateBuildingHeight(tags, area, cx, cz) {
    const hTag = tags["height"] || tags["building:height"];
    if (hTag !== undefined && hTag !== null) {
        const ph = parseFloat(hTag);
        if (!Number.isNaN(ph) && ph >= 2.2) return Math.min(110, ph);
    }
    const lvTag = tags["building:levels"] ?? tags["num_floors"];
    if (lvTag !== undefined && lvTag !== null) {
        const lv = parseFloat(lvTag);
        if (!Number.isNaN(lv) && lv > 0) {
            const roofLv = parseFloat(tags["roof:levels"] || "0") || 0;
            return Math.min(110, lv * 3.35 + roofLv * 2.0);
        }
    }

    const bType = String(tags.building || tags["building:part"] || tags.class || tags.subtype || "yes").toLowerCase();
    const micro = ((Math.abs(Math.floor(cx * 17 + cz * 31)) % 100) * 0.014);

    if (SMALL_BUILDINGS.has(bType)) return 3.4 + micro * 0.4;
    if (HOUSE_BUILDINGS.has(bType)) return 6.6 + micro * 0.8;
    if (LANDMARK_BUILDINGS.has(bType)) return 16.5 + Math.min(14.0, Math.sqrt(area) * 0.22);
    if (IND_BUILDINGS.has(bType)) return 8.8 + Math.min(7.0, Math.sqrt(area) * 0.14);

    const areaFactor = Math.sqrt(Math.max(16, area));
    return Math.min(26.0, 8.2 + areaFactor * 0.28 + micro);
}

function finalizePolygon(rawPts, tags, maxSpan = 260) {
    const pts = [];
    for (const p of rawPts) {
        if (pts.length === 0 || Math.hypot(p.x - pts[pts.length - 1].x, p.z - pts[pts.length - 1].z) > 0.35) {
            pts.push({ x: p.x, z: p.z });
        }
    }
    if (pts.length >= 3 && Math.hypot(pts[0].x - pts[pts.length - 1].x, pts[0].z - pts[pts.length - 1].z) < 0.45) {
        pts.pop();
    }
    if (pts.length < 3) return null;

    let minX = 1e9, maxX = -1e9, minZ = 1e9, maxZ = -1e9;
    for (const p of pts) {
        if (p.x < minX) minX = p.x;
        if (p.x > maxX) maxX = p.x;
        if (p.z < minZ) minZ = p.z;
        if (p.z > maxZ) maxZ = p.z;
    }
    const cx = (minX + maxX) * 0.5;
    const cz = (minZ + maxZ) * 0.5;
    const w = maxX - minX, d = maxZ - minZ;
    if (w < 2.2 || d < 2.2 || w > maxSpan || d > maxSpan) return null;

    const area = signedPolyArea(pts);
    if (area < 4.5) return null;

    const h = estimateBuildingHeight(tags, area, cx, cz);
    const bType = String(tags.building || tags["building:part"] || tags.class || "yes").toLowerCase();
    return { cx, cz, x: cx, z: cz, minX, maxX, minZ, maxZ, w, d, h, pts, bType };
}

function buildPolygonObject(nds, tags, rawNodes) {
    const rawPts = [];
    for (const ref of nds) {
        const p = rawNodes.get(ref);
        if (p) rawPts.push({ x: p.x, z: p.z });
    }
    return finalizePolygon(rawPts, tags, 260);
}

function pointInPoly2D(px, pz, pts) {
    let inside = false;
    for (let i = 0, j = pts.length - 1; i < pts.length; j = i++) {
        const xi = pts[i].x, zi = pts[i].z;
        const xj = pts[j].x, zj = pts[j].z;
        if (((zi > pz) !== (zj > pz)) && (px < ((xj - xi) * (pz - zi)) / ((zj - zi) || 1e-9) + xi)) {
            inside = !inside;
        }
    }
    return inside;
}

function doesBuildingCrossRoad(b, edges) {
    for (const e of edges) {
        if (e.struct === "BRIDGE" || e.struct === "TUNNEL") continue;
        const eMinX = Math.min(e.x1, e.x2), eMaxX = Math.max(e.x1, e.x2);
        const eMinZ = Math.min(e.z1, e.z2), eMaxZ = Math.max(e.z1, e.z2);
        if (b.maxX < eMinX || b.minX > eMaxX || b.maxZ < eMinZ || b.minZ > eMaxZ) continue;
        const dx = e.x2 - e.x1, dz = e.z2 - e.z1;
        const len = Math.hypot(dx, dz);
        const steps = Math.max(2, Math.min(24, Math.ceil(len / 3.0)));
        // Test strictly interior points along the road centerline (15%..85% + midpoint)
        for (let k = 1; k < steps; k++) {
            const t = k / steps;
            const rx = e.x1 + dx * t;
            const rz = e.z1 + dz * t;
            if (rx >= b.minX && rx <= b.maxX && rz >= b.minZ && rz <= b.maxZ) {
                if (pointInPoly2D(rx, rz, b.pts)) return true;
            }
        }
    }
    return false;
}

function isElevatedOrUnderground(tags) {
    if (!tags) return false;
    if (tags.is_underground || tags.location === "underground") return true;
    const layer = parseInt(tags.layer || "0", 10);
    if (!Number.isNaN(layer) && layer < 0) return true;
    const minH = parseFloat(tags.min_height || tags["building:min_height"] || "0");
    if (!Number.isNaN(minH) && minH >= 2.2) return true;
    const minLv = parseFloat(tags["building:min_level"] || tags.min_floor || "0");
    if (!Number.isNaN(minLv) && minLv >= 1) return true;
    if (tags.bridge && tags.bridge !== "no" && tags.bridge !== "false") return true;
    return false;
}

function stitchOuterWays(wayIdList, waysById, rawNodes) {
    const chains = wayIdList
        .map((id) => waysById.get(id)?.nds)
        .filter((nds) => nds && nds.length >= 2)
        .map((nds) => nds.slice());

    const rings = [];
    while (chains.length > 0) {
        let cur = chains.shift();
        let merged = true;
        while (merged && cur[0] !== cur[cur.length - 1]) {
            merged = false;
            const head = cur[0], tail = cur[cur.length - 1];
            for (let i = 0; i < chains.length; i++) {
                const seg = chains[i];
                const sHead = seg[0], sTail = seg[seg.length - 1];
                if (sHead === tail) {
                    cur = cur.concat(seg.slice(1));
                    chains.splice(i, 1);
                    merged = true;
                    break;
                } else if (sTail === tail) {
                    cur = cur.concat(seg.slice(0, -1).reverse());
                    chains.splice(i, 1);
                    merged = true;
                    break;
                } else if (sTail === head) {
                    cur = seg.slice(0, -1).concat(cur);
                    chains.splice(i, 1);
                    merged = true;
                    break;
                } else if (sHead === head) {
                    cur = seg.slice(1).reverse().concat(cur);
                    chains.splice(i, 1);
                    merged = true;
                    break;
                }
            }
        }
        if (cur.length >= 4) {
            const p0 = rawNodes.get(cur[0]), p1 = rawNodes.get(cur[cur.length - 1]);
            // Reject unclosed rings whose endpoints don't match cleanly (prevents 200m diagonal wall artifacts!)
            if (cur[0] === cur[cur.length - 1] || (p0 && p1 && Math.hypot(p0.x - p1.x, p0.z - p1.z) < 4.0)) {
                rings.push(cur);
            }
        }
    }
    return rings;
}

/**
 * Queries Microsoft/Google/Meta AI-extracted satellite building footprints directly
 * from Overture Maps global buildings.pmtiles via serverless HTTP Range Requests!
 */
async function fetchOvertureBuildings(cLat, cLon, radiusM) {
    const Z = 14; // Overture maxzoom is 14 (~1.7km/tile, so 1-4 tiles cover whole city)
    const dLat = radiusM / 110540.0;
    const dLon = radiusM / (111320.0 * Math.cos((cLat * Math.PI) / 180));
    const tx0 = lon2tileX(cLon - dLon, Z), tx1 = lon2tileX(cLon + dLon, Z);
    const ty0 = lat2tileY(cLat + dLat, Z), ty1 = lat2tileY(cLat - dLat, Z);

    const tileCoords = [];
    for (let tx = Math.min(tx0, tx1); tx <= Math.max(tx0, tx1); tx++) {
        for (let ty = Math.min(ty0, ty1); ty <= Math.max(ty0, ty1); ty++) {
            tileCoords.push({ tx, ty });
        }
    }

    const out = [];
    const boundLim = radiusM + 45.0;
    await Promise.all(tileCoords.map(async ({ tx, ty }) => {
        const res = await overtureArchive.getZxy(Z, tx, ty);
        if (!res || !res.data) return;
        const vt = new VectorTile(new Pbf(new Uint8Array(res.data)));
        const layer = vt.layers.building;
        if (!layer) return;

        for (let i = 0; i < layer.length; i++) {
            const feat = layer.feature(i);
            const props = feat.properties || {};
            if (isElevatedOrUnderground(props)) continue;
            const geo = feat.toGeoJSON(tx, ty, Z);
            const g = geo.geometry;
            if (!g) continue;

            const rings = g.type === "Polygon" ? [g.coordinates[0]]
                        : (g.type === "MultiPolygon" ? g.coordinates.map((p) => p[0]) : []);

            for (const ring of rings) {
                if (!ring || ring.length < 3) continue;
                const rawPts = ring.map(([lon, lat]) => latLonToENU(lat, lon, cLat, cLon));
                const b = finalizePolygon(rawPts, props, 280);
                if (!b) continue;
                if (Math.abs(b.cx) > boundLim || Math.abs(b.cz) > boundLim) continue;
                b.source = props["@geometry_source"] || "overture-ai";
                out.push(b);
            }
        }
    }));
    return out;
}

export async function geocodeLocation(query) {
    const trimmed = query.trim();
    const coordMatch = trimmed.match(/^(-?\d+(?:\.\d+)?)\s*[,;\s]\s*(-?\d+(?:\.\d+)?)$/);
    if (coordMatch) {
        const lat = parseFloat(coordMatch[1]);
        const lon = parseFloat(coordMatch[2]);
        if (lat >= -85 && lat <= 85 && lon >= -180 && lon <= 180) {
            return { lat, lon, label: `${lat.toFixed(4)}, ${lon.toFixed(4)}` };
        }
    }
    const url = `https://nominatim.openstreetmap.org/search?format=json&limit=1&q=${encodeURIComponent(trimmed)}`;
    const resp = await fetch(url, { headers: { Accept: "application/json" } });
    if (!resp.ok) throw new Error(`Geocoder HTTP ${resp.status}`);
    const data = await resp.json();
    if (!data || data.length === 0) throw new Error(`Location not found: "${trimmed}"`);
    const item = data[0];
    const shortName = (item.display_name || trimmed).split(",").slice(0, 2).join(",");
    return { lat: parseFloat(item.lat), lon: parseFloat(item.lon), label: shortName };
}

export async function fetchOsmRegion(lat, lon, label = "") {
    const key = `v6:${lat.toFixed(4)},${lon.toFixed(4)}`;
    if (tileCache.has(key)) return tileCache.get(key);

    const radiusM = 245.0;
    const dLat = radiusM / 110540.0;
    const dLon = radiusM / (111320.0 * Math.cos((lat * Math.PI) / 180));
    const bbox = `${(lon - dLon).toFixed(6)},${(lat - dLat).toFixed(6)},${(lon + dLon).toFixed(6)},${(lat + dLat).toFixed(6)}`;

    // Fetch OpenStreetMap XML + Overture Satellite-AI Buildings in parallel!
    const osmPromise = fetch(`https://api.openstreetmap.org/api/0.6/map?bbox=${bbox}`).then(async (resp) => {
        if (!resp.ok) throw new Error(`OSM API HTTP ${resp.status}`);
        return await resp.text();
    });

    const overtureTimeout = new Promise((_, rej) => setTimeout(() => rej(new Error("Overture timeout")), 6000));
    const overturePromise = Promise.race([fetchOvertureBuildings(lat, lon, radiusM), overtureTimeout]).catch(() => []);

    const [xmlText, overtureBldgs] = await Promise.all([osmPromise, overturePromise]);
    const doc = new DOMParser().parseFromString(xmlText, "text/xml");

    const rawNodes = new Map();
    for (const nd of doc.getElementsByTagName("node")) {
        const id = nd.getAttribute("id");
        const nLat = parseFloat(nd.getAttribute("lat"));
        const nLon = parseFloat(nd.getAttribute("lon"));
        const enu = latLonToENU(nLat, nLon, lat, lon);
        rawNodes.set(id, { id, x: enu.x, z: enu.z, y: 0 });
    }

    const waysById = new Map();
    for (const way of doc.getElementsByTagName("way")) {
        const wid = way.getAttribute("id") || "";
        const tags = {};
        for (const t of way.getElementsByTagName("tag")) {
            tags[t.getAttribute("k")] = t.getAttribute("v");
        }
        const nds = [];
        for (const n of way.getElementsByTagName("nd")) {
            nds.push(n.getAttribute("ref"));
        }
        waysById.set(wid, { wid, tags, nds });
    }

    const graphNodes = new Map();
    const adj = new Map();
    const edges = [];
    const roadPolylines = [];
    const footPolylines = [];
    const landPolygons = []; // { pts, kind: "water"|"green"|"plaza" }
    const osmBuildings = [];
    const seenWayBuildings = new Set();

    const ensureNode = (id, yVal = 0) => {
        if (!rawNodes.has(id)) return false;
        if (!graphNodes.has(id)) {
            const p = rawNodes.get(id);
            graphNodes.set(id, { id, x: p.x, y: yVal, z: p.z });
            adj.set(id, []);
        } else if (yVal !== 0) {
            const g = graphNodes.get(id);
            g.y = yVal > 0 ? Math.max(g.y, yVal) : Math.min(g.y, yVal);
        }
        return true;
    };

    for (const rel of doc.getElementsByTagName("relation")) {
        const tags = {};
        for (const t of rel.getElementsByTagName("tag")) {
            tags[t.getAttribute("k")] = t.getAttribute("v");
        }
        if ((!tags.building && !tags["building:part"]) || isElevatedOrUnderground(tags)) continue;
        const outerWays = [];
        for (const m of rel.getElementsByTagName("member")) {
            if (m.getAttribute("type") === "way" && (m.getAttribute("role") === "outer" || m.getAttribute("role") === "")) {
                const ref = m.getAttribute("ref");
                outerWays.push(ref);
                seenWayBuildings.add(ref);
            }
        }
        if (outerWays.length === 0) continue;
        for (const ring of stitchOuterWays(outerWays, waysById, rawNodes)) {
            const b = buildPolygonObject(ring, tags, rawNodes);
            if (b) { b.source = "osm"; osmBuildings.push(b); }
        }
    }

    for (const { wid, tags, nds } of waysById.values()) {
        if (tags.highway && ROAD_WIDTH_TABLE[tags.highway] && nds.length >= 2) {
            const hw = tags.highway;
            let width = ROAD_WIDTH_TABLE[hw];
            if (tags.lanes && !Number.isNaN(parseInt(tags.lanes, 10))) {
                const lanes = Math.max(1, Math.min(6, parseInt(tags.lanes, 10)));
                width = Math.max(7.5, lanes * 3.5);
            }
            const oneway = tags.oneway === "yes" || tags.oneway === "1" || tags.oneway === "true";
            const layerVal = parseInt(tags.layer || "0", 10) || 0;
            let struct = "NORMAL";
            let yNode = 0;
            if ((tags.bridge && tags.bridge !== "no" && tags.bridge !== "false") || layerVal > 0) {
                struct = "BRIDGE";
                yNode = Math.max(4.5, layerVal * 4.5);
            } else if ((tags.tunnel && tags.tunnel !== "no" && tags.tunnel !== "false") || layerVal < 0) {
                struct = "TUNNEL";
                yNode = Math.min(-3.5, layerVal * 3.5);
            }

            const streetName = tags.name || tags.ref || "";
            const polyPts = [];
            for (const nid of nds) {
                if (ensureNode(nid, yNode)) {
                    const nd = graphNodes.get(nid);
                    if (polyPts.length === 0 || Math.hypot(nd.x - polyPts[polyPts.length - 1].x, nd.z - polyPts[polyPts.length - 1].z) > 0.8) {
                        polyPts.push({ id: nid, x: nd.x, z: nd.z });
                    }
                }
            }
            if (polyPts.length >= 2) {
                roadPolylines.push({ wid, pts: polyPts, width, hw, struct, name: streetName, oneway });
            }

            for (let i = 0; i < nds.length - 1; i++) {
                const u = nds[i], v = nds[i + 1];
                if (!ensureNode(u, yNode) || !ensureNode(v, yNode) || u === v) continue;
                const nu = graphNodes.get(u), nv = graphNodes.get(v);
                const dist = Math.hypot(nv.x - nu.x, nv.z - nu.z);
                if (dist < 1.2) continue;
                edges.push({
                    u, v, x1: nu.x, y1: nu.y, z1: nu.z,
                    x2: nv.x, y2: nv.y, z2: nv.z,
                    width, hw, struct, name: streetName, dist
                });
                adj.get(u).push({ to: v, cost: dist });
                adj.get(v).push({ to: u, cost: oneway ? dist * 35.0 : dist });
            }
        } else if ((tags.building || tags["building:part"]) && nds.length >= 3 && !seenWayBuildings.has(wid)) {
            seenWayBuildings.add(wid);
            if (isElevatedOrUnderground(tags)) continue;
            // Require closed way loop (prevents giant unclosed diagonal building ribbons crossing roads!)
            const pFirst = rawNodes.get(nds[0]), pLast = rawNodes.get(nds[nds.length - 1]);
            if (nds[0] !== nds[nds.length - 1] && (!pFirst || !pLast || Math.hypot(pFirst.x - pLast.x, pFirst.z - pLast.z) > 4.0)) {
                continue;
            }
            const b = buildPolygonObject(nds, tags, rawNodes);
            if (b) { b.source = "osm"; osmBuildings.push(b); }
        } else if (tags.highway && FOOT_HIGHWAYS.has(tags.highway) && nds.length >= 2) {
            const fPts = [];
            for (const nid of nds) {
                const p = rawNodes.get(nid);
                if (p && (fPts.length === 0 || Math.hypot(p.x - fPts[fPts.length - 1].x, p.z - fPts[fPts.length - 1].z) > 1.0)) {
                    fPts.push({ x: p.x, z: p.z });
                }
            }
            if (fPts.length >= 2) footPolylines.push(fPts);
        } else if (nds.length >= 3 && !tags.highway) {
            let kind = null;
            if (tags.natural === "water" || tags.water || tags.waterway === "riverbank") kind = "water";
            else if (GREEN_LANDUSE.has(tags.landuse) || GREEN_LEISURE.has(tags.leisure) || tags.natural === "wood" || tags.natural === "grassland") kind = "green";
            else if (tags.amenity === "parking" || tags.landuse === "commercial" || tags.landuse === "industrial" || tags.place === "square") kind = "plaza";
            if (kind) {
                const lp = [];
                for (const nid of nds) {
                    const p = rawNodes.get(nid);
                    if (p && (lp.length === 0 || Math.hypot(p.x - lp[lp.length - 1].x, p.z - lp[lp.length - 1].z) > 0.8)) {
                        lp.push({ x: p.x, z: p.z });
                    }
                }
                if (lp.length >= 3) {
                    const pStart = rawNodes.get(nds[0]), pEnd = rawNodes.get(nds[nds.length - 1]);
                    if (nds[0] === nds[nds.length - 1] || (pStart && pEnd && Math.hypot(pStart.x - pEnd.x, pStart.z - pEnd.z) < 6.0)) {
                        landPolygons.push({ pts: lp, kind });
                    }
                }
            }
        }
    }

    // Reject any OSM or Overture building polygon crossing a drivable street centerline!
    const cleanOsmBuildings = osmBuildings.filter((b) => !doesBuildingCrossRoad(b, edges));
    const buildings = cleanOsmBuildings.slice();
    let overtureAdded = 0;
    for (const ob of overtureBldgs) {
        let skip = doesBuildingCrossRoad(ob, edges);
        if (!skip) {
            for (const sb of cleanOsmBuildings) {
                if (ob.minX <= sb.maxX + 1.5 && ob.maxX >= sb.minX - 1.5 &&
                    ob.minZ <= sb.maxZ + 1.5 && ob.maxZ >= sb.minZ - 1.5) {
                    skip = true;
                    break;
                }
            }
        }
        if (!skip) {
            buildings.push(ob);
            overtureAdded++;
        }
    }

    if (edges.length < 3) {
        throw new Error(`No drivable roads found in OSM around ${lat.toFixed(4)}, ${lon.toFixed(4)}`);
    }

    const region = {
        lat, lon,
        label: label || `${lat.toFixed(4)}, ${lon.toFixed(4)}`,
        nodes: graphNodes,
        adj,
        edges,
        roadPolylines,
        footPolylines,
        landPolygons,
        buildings,
        osmBldgCount: cleanOsmBuildings.length,
        overtureBldgCount: overtureAdded
    };
    tileCache.set(key, region);
    return region;
}
