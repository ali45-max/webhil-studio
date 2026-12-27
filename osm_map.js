// ============================================================================
// WebHIL Studio - Live OpenStreetMap (OSM) GPS -> 3D ENU Vector Map Engine
// Browser-native port of Ali Arpacı's gps_map_engine.py (stm32-autonomous-hil-sim):
// Fetches real streets, widths, oneways, bridges/tunnels, and 3D buildings
// anywhere on Earth via CORS-enabled OpenStreetMap + Nominatim APIs.
// ============================================================================

export const OSM_PRESETS = {
    ortakoy:   { label: "Ortakoy, Istanbul",    lat: 41.0478, lon: 29.0273 },
    munich:    { label: "Isartor, Munich",      lat: 48.1349, lon: 11.5819 },
    gaziantep: { label: "Gaziantep Teknopark",  lat: 37.0378, lon: 37.3125 },
    tokyo:     { label: "Shibuya, Tokyo",       lat: 35.6595, lon: 139.7004 }
};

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

const tileCache = new Map();

function latLonToENU(lat, lon, cLat, cLon) {
    const radLat = (cLat * Math.PI) / 180;
    return {
        x: (lon - cLon) * 111320.0 * Math.cos(radLat),
        // Positive South (+Z in WebGL) vs North (-Z) aligns compass North cleanly with -Z
        z: -(lat - cLat) * 110540.0
    };
}

/**
 * Resolves either "lat, lon" string or free-text city/street query via Nominatim.
 */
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

/**
 * Fetches and parses an OSM XML tile (~380m x 380m around lat/lon) into ENU graph & 3D buildings.
 */
export async function fetchOsmRegion(lat, lon, label = "") {
    const key = `${lat.toFixed(4)},${lon.toFixed(4)}`;
    if (tileCache.has(key)) return tileCache.get(key);

    const radiusM = 185.0;
    const dLat = radiusM / 110540.0;
    const dLon = radiusM / (111320.0 * Math.cos((lat * Math.PI) / 180));
    const bbox = `${(lon - dLon).toFixed(6)},${(lat - dLat).toFixed(6)},${(lon + dLon).toFixed(6)},${(lat + dLat).toFixed(6)}`;

    const resp = await fetch(`https://api.openstreetmap.org/api/0.6/map?bbox=${bbox}`);
    if (!resp.ok) throw new Error(`OSM API HTTP ${resp.status}`);
    const xmlText = await resp.text();
    const doc = new DOMParser().parseFromString(xmlText, "text/xml");

    const rawNodes = new Map();
    for (const nd of doc.getElementsByTagName("node")) {
        const id = nd.getAttribute("id");
        const nLat = parseFloat(nd.getAttribute("lat"));
        const nLon = parseFloat(nd.getAttribute("lon"));
        const enu = latLonToENU(nLat, nLon, lat, lon);
        rawNodes.set(id, { id, x: enu.x, z: enu.z, y: 0 });
    }

    const graphNodes = new Map();
    const adj = new Map();
    const edges = [];
    const buildings = [];
    const seenBuildings = new Set();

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

            for (let i = 0; i < nds.length - 1; i++) {
                const u = nds[i], v = nds[i + 1];
                if (!ensureNode(u, yNode) || !ensureNode(v, yNode) || u === v) continue;
                const nu = graphNodes.get(u), nv = graphNodes.get(v);
                const dist = Math.hypot(nv.x - nu.x, nv.z - nu.z);
                if (dist < 1.2) continue;
                edges.push({
                    u, v, x1: nu.x, y1: nu.y, z1: nu.z,
                    x2: nv.x, y2: nv.y, z2: nv.z,
                    width, hw, struct, name: tags.name || tags.ref || "", dist
                });
                adj.get(u).push({ to: v, cost: dist });
                adj.get(v).push({ to: u, cost: oneway ? dist * 35.0 : dist });
            }
        } else if (tags.building && nds.length >= 3 && !seenBuildings.has(wid)) {
            seenBuildings.add(wid);
            const pts = [];
            for (const ref of nds) {
                const p = rawNodes.get(ref);
                if (!p) continue;
                if (pts.length === 0 || Math.hypot(p.x - pts[pts.length - 1].x, p.z - pts[pts.length - 1].z) > 0.35) {
                    pts.push({ x: p.x, z: p.z });
                }
            }
            if (pts.length >= 3 && Math.hypot(pts[0].x - pts[pts.length - 1].x, pts[0].z - pts[pts.length - 1].z) < 0.4) {
                pts.pop();
            }
            if (pts.length < 3) continue;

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
            if (w < 2.0 || d < 2.0 || w > 120 || d > 120) continue;

            let h = 11.0 + (Math.abs(Math.floor(cx * 3 + cz * 7)) % 14);
            if (tags["height"]) {
                const ph = parseFloat(tags["height"]);
                if (!Number.isNaN(ph) && ph > 2) h = Math.min(85, ph);
            } else if (tags["building:levels"]) {
                const lv = parseFloat(tags["building:levels"]);
                if (!Number.isNaN(lv) && lv > 0) h = Math.min(85, lv * 3.4);
            }

            buildings.push({ cx, cz, x: cx, z: cz, minX, maxX, minZ, maxZ, w, d, h, pts });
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
        buildings
    };
    tileCache.set(key, region);
    return region;
}
