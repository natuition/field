/*
 * Satellite map (Mapbox), or a plain drawing when it cannot be loaded: no Internet,
 * no WebGL. The rest of the page never depends on it.
 */

// Public token, already in static/js/mapUtil.js
const TOKEN = "pk.eyJ1IjoidmluY2VudGxiIiwiYSI6ImNrY2F2YTA5NjF5c3kzMG8wbG5zbjk5cjcifQ.p9V3BtVZngNW1L8MRoALaw";
const MAPBOX = "https://api.mapbox.com/mapbox-gl-js/v2.14.1/mapbox-gl";
const MAPBOX_TIMEOUT = 10000;
const PARIS = [2.3499075, 48.85304];

const FIELD = "#0620FB", OTHER = "#888", PATH = "#ff00e0", INSTRUCTION = "#FF8C15";

const model = {
    field: [], others: [], draft: null, track: [], previous: [], instructions: [], position: null };
let container = null;
let drawer = null;
let follow = true;

const outline = () => model.draft || model.field;

function centre(points) {
    return [0, 1].map((axis) => points.reduce((sum, point) => sum + point[axis], 0) / points.length);
}

function feature(type, coordinates, properties = {}) {
    const empty = !coordinates || coordinates.length === 0;
    return { type: "FeatureCollection",
        features: empty ? [] : [{ type: "Feature", properties, geometry: { type, coordinates } }] };
}

class Satellite {
    constructor(mapbox) {
        this.map = mapbox;
        const layers = [
            ["others", "fill", { "fill-color": OTHER, "fill-opacity": 0.4 }],
            ["others_line", "line", { "line-color": OTHER, "line-width": 4 }],
            ["field", "fill", { "fill-color": FIELD, "fill-opacity": 0.4 }],
            ["field_line", "line", { "line-color": FIELD, "line-width": 4 }],
            ["start", "symbol", null, { "icon-rotate": ["get", "rotate"], "icon-rotation-alignment": "map",
                "icon-image": "nav-img", "icon-size": 0.3 }],
            ["instruction_line", "line", { "line-color": INSTRUCTION, "line-width": 2 }],
            ["instruction_points", "circle", { "circle-color": INSTRUCTION, "circle-radius": 3 }],
            ["path", "line", { "line-color": PATH, "line-width": 2 }],
            ["position", "circle", { "circle-color": PATH, "circle-radius": 5 }],
        ];
        for (const [id, type, paint, layout] of layers) {
            this.map.addSource(id, { type: "geojson", data: feature("Point", []) });
            const layer = { id, type, source: id };
            if (paint) layer.paint = paint;
            layer.layout = layout || (type === "line" ? { "line-join": "round", "line-cap": "round" } : {});
            this.map.addLayer(layer);
        }
    }

    set(id, type, coordinates, properties) {
        this.map.getSource(id).setData(feature(type, coordinates, properties));
    }

    draw() {
        const field = outline();
        this.set("others", "MultiPolygon", model.others.map((points) => [points]));
        this.set("others_line", "MultiLineString", model.others);
        this.set("field", "Polygon", field.length > 3 ? [field] : []);
        this.set("field_line", "LineString", field);
        if (field.length > 1) {
            const last = field[field.length - 1], next = field[1];
            this.set("start", "Point", last, {
                rotate: Math.atan2(next[0] - last[0], next[1] - last[1]) * 180 / Math.PI });
        } else {
            this.set("start", "Point", []);
        }
        this.set("instruction_line", "LineString", model.instructions.length > 1 ? model.instructions : []);
        this.set("instruction_points", "MultiPoint", model.instructions);
        this.set("path", "MultiLineString",
            [...model.previous, model.track].filter((points) => points.length > 1));
        this.set("position", "Point", model.position);
    }

    lookAt(points) { this.map.flyTo({ center: centre(points), speed: 2, zoom: 17 }); }

    pan(point) { this.map.panTo(point); }
}

class Plan {
    constructor() {
        this.canvas = document.createElement("canvas");
        this.canvas.className = "plan";
        container.replaceChildren(this.canvas);
        new ResizeObserver(() => this.draw()).observe(container);
    }

    draw() {
        const width = container.clientWidth, height = container.clientHeight;
        const points = [...outline(), ...model.track, ...(model.position ? [model.position] : [])];
        if (!width || !height) return;
        const ratio = window.devicePixelRatio || 1;
        this.canvas.width = width * ratio;
        this.canvas.height = height * ratio;
        if (!points.length) return;
        const context = this.canvas.getContext("2d");
        context.scale(ratio, ratio);

        const shrink = Math.cos(points[0][1] * Math.PI / 180);
        const xs = points.map((point) => point[0] * shrink), ys = points.map((point) => point[1]);
        const middle = [(Math.min(...xs) + Math.max(...xs)) / 2, (Math.min(...ys) + Math.max(...ys)) / 2];
        const size = Math.max((Math.max(...xs) - Math.min(...xs)) / width,
            (Math.max(...ys) - Math.min(...ys)) / height, 2e-7);
        const place = (point) => [width / 2 + (point[0] * shrink - middle[0]) / size * 0.8,
            height / 2 - (point[1] - middle[1]) / size * 0.8];
        const line = (coordinates, color, thickness, fill) => {
            if (coordinates.length < 2) return;
            context.beginPath();
            coordinates.map(place).forEach(([x, y]) => context.lineTo(x, y));
            if (fill) {
                context.globalAlpha = 0.4;
                context.fillStyle = color;
                context.fill();
                context.globalAlpha = 1;
            }
            context.strokeStyle = color;
            context.lineWidth = thickness;
            context.stroke();
        };
        model.others.forEach((other) => line(other, OTHER, 4, true));
        line(outline(), FIELD, 4, true);
        line(model.instructions, INSTRUCTION, 2);
        [...model.previous, model.track].forEach((path) => line(path, PATH, 2));
        if (model.position) {
            context.beginPath();
            context.arc(...place(model.position), 5, 0, 2 * Math.PI);
            context.fillStyle = PATH;
            context.fill();
        }
    }

    lookAt() { /* always shows everything */ }

    pan() { /* always shows everything */ }
}

function loadMapbox() {
    return new Promise((resolve, reject) => {
        const timer = setTimeout(() => reject(new Error("too slow")), MAPBOX_TIMEOUT);
        const fail = (error) => {
            clearTimeout(timer);
            reject(error);
        };
        const style = document.createElement("link");
        style.rel = "stylesheet";
        style.href = MAPBOX + ".css";
        const script = document.createElement("script");
        script.src = MAPBOX + ".js";
        script.onerror = () => fail(new Error("no map"));
        script.onload = () => {
            if (!mapboxgl.supported()) return fail(new Error("no WebGL"));
            mapboxgl.accessToken = TOKEN;
            const place = document.createElement("div");
            place.style = "position:absolute;inset:0";
            container.replaceChildren(place);
            const mapbox = new mapboxgl.Map({
                container: place, style: "mapbox://styles/mapbox/satellite-v9", projection: "globe",
                center: outline().length ? centre(outline()) : PARIS,
                zoom: outline().length ? 17.5 : 16.5 });
            const failed = () => {
                mapbox.remove();
                fail(new Error("no map"));
            };
            mapbox.once("error", failed);
            mapbox.once("load", () => {
                mapbox.off("error", failed);
                clearTimeout(timer);
                mapbox.loadImage(new URL("../static/nav.png", location).href, (error, image) => {
                    if (!error) mapbox.addImage("nav-img", image);
                    resolve(new Satellite(mapbox));
                });
            });
            return undefined;
        };
        document.head.append(style, script);
    });
}

function draw() {
    if (drawer) drawer.draw();
}

export const map = {
    async open(place) {
        if (container) return;
        container = place;
        try {
            drawer = await loadMapbox();
            if (outline().length) drawer.lookAt(outline());
        } catch (error) {
            drawer = new Plan();
        }
        draw();
    },

    setFields({ current, fields }) {
        const field = fields.find(({ name }) => name === current);
        const points = field ? field.points : [];
        const moved = JSON.stringify(points) !== JSON.stringify(outline());
        model.draft = null;
        model.field = points;
        model.others = fields.filter((other) => other !== field && other.points.length)
            .map((other) => other.points);
        if (moved && points.length && drawer) drawer.lookAt(points);
        draw();
    },

    setDraft(points) {
        model.draft = points;
        if (drawer && points.length) drawer.lookAt(points);
        draw();
    },

    setTracks(tracks) {
        Object.assign(model, tracks);
        draw();
    },

    /* Returns true when points were missed: the whole track must be read again. */
    addPosition({ point, index }) {
        const recording = index !== null;
        model.position = point;
        if (recording && index === 1) model.track = [];
        const missed = recording && index !== model.track.length + 1;
        if (recording && !missed) model.track.push(point);
        if (drawer && (recording || follow)) drawer.pan(point);
        if (drawer) follow = false;
        draw();
        return missed && index > model.track.length;
    },
};
