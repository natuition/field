/*
 * The only module that talks to the robot. The contract is in docs/ui-api.md.
 *
 * The robot is the server of this page, or the one given in the address:
 * index.html?robot=http://192.0.2.10
 */

const API = "/api/v1";
const REQUEST_TIMEOUT = 15000;
const STOP_TIMEOUT = 1000;

export class RobotError extends Error {
    constructor(status, code, message) {
        super(message);
        this.status = status;
        this.code = code;
    }
}

function robotOrigin() {
    const address = new URLSearchParams(location.search).get("robot");
    if (!address) return location.origin;
    const url = new URL(address);
    if (url.protocol !== "http:" && url.protocol !== "https:") throw new Error("bad robot address");
    return url.origin;
}

class RobotClient {
    constructor() {
        this.origin = robotOrigin();
        this.connected = false;
        this.listeners = {};
        this.sequence = 0;
        this.socket = null;
    }

    /* Live events: connected, disconnected, state, voltage, gps, position, previous_track,
       instructions, field_draft, fields_changed, statistics, notification, work_started */
    on(event, callback) {
        (this.listeners[event] = this.listeners[event] || []).push(callback);
    }

    emit(event, data) {
        for (const callback of this.listeners[event] || []) callback(data);
    }

    connect() {
        this.socket = io.connect(this.origin + API, { reconnectionDelayMax: 2000 });
        this.socket.on("connect", () => {
            this.connected = true;
            this.emit("connected");
        });
        const lost = () => {
            if (!this.connected && this.lostOnce) return;
            this.connected = false;
            this.lostOnce = true;
            this.emit("disconnected");
        };
        this.socket.on("disconnect", lost);
        this.socket.on("connect_error", lost);
        for (const event of ["state", "voltage", "gps", "position", "previous_track", "instructions",
            "field_draft", "fields_changed", "statistics", "notification", "work_started"]) {
            this.socket.on(event, (data) => this.emit(event, data));
        }
    }

    async request(method, path, body) {
        const abort = new AbortController();
        const timer = setTimeout(() => abort.abort(), REQUEST_TIMEOUT);
        try {
            const options = { method, signal: abort.signal, cache: "no-store" };
            if (method !== "GET") {
                options.headers = { "Content-Type": "application/json" };
                options.body = JSON.stringify(body || {});
            }
            const response = await fetch(this.origin + API + path, options);
            const data = await response.json().catch(() => ({}));
            if (!response.ok) {
                const error = data.error || {};
                throw new RobotError(response.status, error.code || "http", error.message || response.statusText);
            }
            return data;
        } finally {
            clearTimeout(timer);
        }
    }

    /* Address given by the robot, relative or absolute */
    url(address) { return new URL(address, this.origin).href; }

    /* Same robot, other page of this interface */
    page(name) { return name + location.search; }

    /* Pages that are not part of this interface yet */
    legacyPage(name) { return this.origin + "/" + name; }

    // Reading
    state() { return this.request("GET", "/state"); }
    texts(language) { return this.request("GET", "/languages/" + encodeURIComponent(language)); }
    fields() { return this.request("GET", "/fields"); }
    track() { return this.request("GET", "/track"); }
    settings() { return this.request("GET", "/settings"); }

    // Zones
    selectField(name) { return this.request("PUT", "/fields/current", { name }); }
    removeField(name) { return this.request("DELETE", "/fields?name=" + encodeURIComponent(name)); }
    createField(length) { return this.request("POST", "/fields/draft", { length }); }
    resizeDraft(length) { return this.request("PATCH", "/fields/draft", { length }); }
    saveDraft(length, name) { return this.request("POST", "/fields/draft/validate", { length, name }); }

    // Commands
    validateChecklist(strategy) { return this.request("POST", "/checklist/validate", { strategy }); }
    start() { return this.request("POST", "/commands/start"); }
    continueWork() { return this.request("POST", "/commands/continue"); }
    resumeDemo() { return this.request("POST", "/commands/demo-resume"); }
    releaseWheels(released) { return this.request("PUT", "/wheels", { released }); }
    saveSettings(values) { return this.request("PATCH", "/settings", values); }
    restartApp() { return this.request("POST", "/system/restart-app"); }

    /* Live channel first. Without an answer in one second, HTTP too: the robot
       recognises the identifier and handles it once. */
    stop() {
        const id = Date.now().toString(36) + Math.random().toString(36).slice(2);
        const byHttp = () => this.request("POST", "/commands/stop", { id });
        if (!this.connected) return byHttp();
        return new Promise((resolve, reject) => {
            const timer = setTimeout(() => byHttp().then(resolve, reject), STOP_TIMEOUT);
            this.socket.emit("stop", { id }, (answer) => {
                clearTimeout(timer);
                resolve(answer);
            });
        });
    }

    /* Never kept for later: an old order must not move the robot after a cut. */
    joystick(x, y) {
        if (!this.connected) return false;
        this.sequence += 1;
        this.socket.emit("joystick", { x, y, seq: this.sequence });
        return true;
    }
}

export const robot = new RobotClient();
