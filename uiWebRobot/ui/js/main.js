import { robot } from "./robot-client.js";
import { loadTexts, text } from "./texts.js";
import { alertError, alertFor, askConfirm, askText, closeQuestion, setOffline, setPopup } from "./popup.js";
import { enableJoystick, showJoystick } from "./joystick.js";
import { clearStatistics, showStatistics } from "./statistics.js";
import { closeChecklist, drawChecklist, openChecklist } from "./checklist.js";
import { map } from "./map.js";
import { setFullScreenButton } from "./screen.js";

// A robot without a position sends nothing. Silence only means "no GPS" in the states that send
// positions all the time: while a zone is created, the robot keeps them for itself.
const GPS_SILENCE = { wait_working: 5000, working: 20000 };
const RESTART_LIMIT = 40000;
const LEGACY = { calibrate: "calibrate", actuator_screening: "actuator_screening" };
const GPS = {
    1: ["only_gps", "#FF9532"], 2: ["only_gps", "#FF9532"], 5: ["only_gps", "#FF9532"],
    4: ["gps_with_rtk", "#58b166"],
};
const BLOCAGE = {
    true: ["Physical_blocage_detected", "warning"],
    reversing: ["Physical_blocage_reversing", "warning"],
    blocked: ["Physical_blocage_blocked", "danger"],
    reloading: ["Physical_blocage_reloading", "success"],
};

const element = (id) => document.getElementById(id);

let state = null;
let view = null;
let voltage = null;
let gps = "no_gps";
let restarting = false; // asked from the error page
let gpsTimer = null;
let lastGps = { quality: 0, time: -Infinity };
let stateTime = -Infinity; // when this page saw the state change
let fields = { current: null, fields: [] };
let launching = false; // this page saw the work being launched and waits for main.py
let length = null; // last length given by the robot

// Drawing. Everything comes from the state of the robot.

function drawButton(button, { label, classes = "", mode }) {
    const finished = button.classList.contains("active") && mode !== "active" &&
        !classes.includes("stop") && !classes.includes("arret");
    button.className = `unselectable ${classes} ${mode === "enabled" ? "" : mode}`;
    button.disabled = mode === "disabled";
    button.querySelector(".submit").textContent = label;
    if (finished) {
        // The green tick of the legacy page, never on a stop button
        button.classList.add("active", "finished");
        setTimeout(() => {
            if (button.classList.contains("finished")) button.classList.remove("active", "finished");
        }, 1000);
    }
}

function stopButton(value) {
    if (value === "charging" || state.busy === "stop") return "active"; // may be pressed again
    return value ? "enabled" : "disabled";
}

/* Without power the legacy page refuses to launch anything. While working, main.py decides. */
function hasPower() {
    return !voltage || voltage.status === "ok" || voltage.source === "main" && state.state === "working";
}

function drawWork(controls) {
    for (const [id, key, label] of [["start", "startButton", "Start"], ["continue", "continueButton", "Continue"]]) {
        const value = controls[key];
        const mine = state.busy === id || launching && value === null;
        const button = element(id);
        if (value === null && !mine) {
            button.dataset.action = "stop";
            drawButton(button, { label: text("Stop"), classes: "begin__button--stop",
                mode: stopButton(controls.stopButton) });
            continue;
        }
        button.dataset.action = id;
        let mode = "disabled";
        if (mine || value === "charging") mode = "active";
        else if (value === true && !state.busy && hasPower() && fields.current) mode = "enabled";
        drawButton(button, { label: text(label), classes: "begin__button--" + id, mode });
    }
    const demo = element("demo_resume");
    demo.classList.toggle("display-none", !state.config.demo_mode);
    demo.disabled = controls.stopButton !== true || launching || state.state !== "working";
    demo.classList.toggle("disabled", demo.disabled);
}

function drawZone(controls) {
    const button = element("field_button");
    const value = controls.fieldButton;
    if (value === null) {
        button.dataset.action = "stop";
        drawButton(button, { label: text("Stop"), classes: "arret", mode: stopButton(controls.stopButton) });
    } else if (value === "validate") {
        button.dataset.action = "validate";
        drawButton(button, { label: text("Validate zone"), mode: state.busy === "validate_draft" ? "active" : "enabled" });
    } else {
        button.dataset.action = "create";
        let mode = value === true && !state.busy && hasPower() ? "enabled" : "disabled";
        if (value === "charging" || state.busy === "create_field") mode = "active";
        drawButton(button, { label: text("New zone"), mode });
    }

    const waiting = state.state === "wait_working" && !state.busy;
    const remove = element("remove_field");
    remove.disabled = !waiting || !controls.removeFieldButton || !fields.fields.length;
    remove.classList.toggle("disabled", remove.disabled);
    element("trash").setAttribute("fill", remove.disabled ? "#5d61646b" : "#FFF");
    element("field_selector").disabled = !waiting || !fields.fields.length;

    const wheels = element("wheels");
    const released = controls.wheelButton === true;
    wheels.src = `../static/${released ? "unlock" : "lock"}.png`;
    wheels.style = released ? "margin-left: 5px" : "margin-right: 5px";
    wheels.classList.toggle("disabled-wheel", !waiting || controls.wheelButton === null);

    const slider = element("length");
    const { min, max, step } = state.config.slider;
    Object.assign(slider, { min, max, step });
    if (controls.slider !== length) {
        length = controls.slider;
        slider.value = length;
    }
    // Only useful once both points are measured. A new zone starts with the default length.
    element("length_control").classList.toggle("display-none", value !== "validate");
    element("length_value").textContent = "\u00a0" + slider.value;
}

function drawFields() {
    const selector = element("field_selector");
    const title = new Option(text(fields.fields.length ? "Choose_field" : "no_field"));
    title.disabled = true;
    selector.replaceChildren(title, ...fields.fields.map(({ name }) => new Option(name, name)));
    selector.selectedIndex = fields.fields.findIndex(({ name }) => name === fields.current) + 1;
}

function drawMain() {
    const controls = state.controls;
    const working = (controls.startButton === null || controls.continueButton === null) && !launching;
    element("ruler").classList.toggle("display-none", working);
    element("statistics").classList.toggle("display-none", !working);
    element("joystick").classList.toggle("display-none", working || !controls.joystick && !launching);
    drawWork(controls);
    drawZone(controls);
    // The robot only listens to the joystick in these two states
    enableJoystick(robot.connected && hasPower() && !controls.physicalBlocage &&
        (state.state === "wait_working" && !["start", "continue"].includes(state.busy) || state.state === "create_field"));
    if (!working) showJoystick();
}

function drawError() {
    const reason = (state.error || {}).reason || "";
    element("error_reason").textContent = reason;
    element("error_details").classList.toggle("display-none", !reason);
    const button = element("error_restart");
    button.disabled = restarting;
    button.classList.toggle("active", restarting);
    button.querySelector("span").textContent = text(restarting ? "Restarting" : "Restart application");
}

function draw() {
    if (!state) return;
    for (const label of document.querySelectorAll("[data-serial]")) label.textContent = state.serial_number;
    const blocage = state.controls && BLOCAGE[state.controls.physicalBlocage];
    setPopup("blocage", blocage ? text(blocage[0]) : null, blocage && blocage[1]);
    if (view === "check") drawChecklist(state, voltage);
    if (view === "main") drawMain();
    if (view === "error") drawError();
}

// State

async function setState(next) {
    if (next.state in LEGACY) {
        window.top.location.href = robot.legacyPage(LEGACY[next.state]);
        return;
    }
    const previous = state;
    if (previous && previous.state !== "working" && next.state === "working") launching = !next.work_ready;
    if (next.state !== "working" || next.work_ready) launching = false;
    state = next;
    if (next.state !== "error") restarting = false;
    if (next.telemetry.voltage) voltage = next.telemetry.voltage;

    const wanted = { check: "check", error: "error" }[next.state] || "main";
    if (wanted !== view) {
        if (view === "check") closeChecklist();
        view = wanted;
        for (const name of ["main", "check", "error"]) {
            element("view_" + name).classList.toggle("display-none", name !== view);
        }
        if (view === "check") openChecklist();
        if (view === "main") map.open(element("map__header"));
    }
    draw();

    if (previous && previous.state !== next.state) {
        closeQuestion();
        stateTime = performance.now();
        checkGps();
        if (next.state === "working") clearStatistics();
        if (["working", "wait_working"].includes(next.state)) loadTrack();
        if (next.state === "wait_working") loadFields();
    }
    if (await loadTexts(next.language)) {
        drawGps();
        drawFields();
        draw();
    }
}

async function loadFields() {
    fields = await robot.fields();
    drawFields();
    map.setFields(fields);
    draw();
}

async function loadTrack() {
    map.setTracks(await robot.track()); // the statistics follow by the live channel
}

function drawGps() {
    const [label, color] = Object.values(GPS).find(([name]) => name === gps) || ["no_gps", "#FF3232"];
    element("gps_quality_indicator_text").textContent = text(label);
    element("gps_indicator").style.backgroundColor = color;
}

function setGps(quality, age = 0) {
    lastGps = { quality, time: performance.now() - age * 1000 };
    checkGps();
}

/* A new state gets the whole delay before its silence counts */
function checkGps() {
    clearTimeout(gpsTimer);
    const limit = GPS_SILENCE[state && state.state] || Infinity;
    const left = Math.max(lastGps.time, stateTime) + limit - performance.now();
    gps = left > 0 && GPS[lastGps.quality] ? GPS[lastGps.quality][0] : "no_gps";
    if (left > 0 && left < Infinity) gpsTimer = setTimeout(checkGps, left);
    drawGps();
}

function setVoltage(data) {
    voltage = data;
    const [label, color, width] = {
        ok: [data.value + " V", "#58b166", "70px"],
        bumper: ["Bumper", "#FF3232", "95px"],
        resetting: [text("Resetting"), "#FF9532", "95px"],
    }[data.status] || ["…", "#58b166", "70px"];
    for (const indicator of document.querySelectorAll(".voltage")) {
        indicator.textContent = label;
        indicator.parentElement.style.backgroundColor = color;
        indicator.parentElement.style.width = width;
    }
    draw();
}

async function refresh() {
    const next = await robot.state();
    launching = false;
    await setState(next);
    if (next.telemetry.voltage) setVoltage(next.telemetry.voltage);
    if (next.telemetry.gps) setGps(next.telemetry.gps.quality, next.telemetry.gps.age);
    if (view === "main") await Promise.all([loadFields(), loadTrack()]);
}

// Actions

/* A refusal means that the page was late: show the message and read the state again. */
async function send(command) {
    try {
        return await command();
    } catch (error) {
        if (!error.status) setOffline(!robot.connected);
        else if (error.code !== "zone_refused") alertError(error, 3000);
        robot.state().then(setState).catch(() => {});
        return null;
    }
}

function withGps(command) {
    if (gps === "no_gps") alertFor(text("alert_on_no_gps"));
    else send(command);
}

function defaultFieldName() {
    const now = new Date();
    const two = (value) => String(value).padStart(2, "0");
    return `${two(now.getDate())}/${two(now.getMonth() + 1)}/${now.getFullYear()} ` +
        `${two(now.getHours())}:${two(now.getMinutes())}:${two(now.getSeconds())}`;
}

const ACTIONS = {
    start: () => withGps(() => robot.start()),
    continue: () => withGps(() => robot.continueWork()),
    create: () => withGps(() => robot.createField(Number(element("length").value))),
    stop: () => {
        robot.stop().catch(() => alertFor(text("Offline")));
    },
    validate: async () => {
        const proposed = defaultFieldName();
        const name = await askText(text("Choose_field_name"), text("Validate"), proposed);
        if (name === null) return; // back to the length
        send(() => robot.saveDraft(Number(element("length").value), name || proposed));
    },
};

for (const id of ["start", "continue", "field_button"]) {
    element(id).addEventListener("click", () => ACTIONS[element(id).dataset.action]());
}
element("demo_resume").addEventListener("click", () => send(() => robot.resumeDemo()));
element("remove_field").addEventListener("click", async () => {
    const name = element("field_selector").value; // the one on screen when the question is asked
    const sure = await askConfirm(text("Check_remove_zone"), text("Delete"), { icon: "fa-trash", level: "danger" });
    if (sure) send(() => robot.removeField(name));
});
element("wheels").addEventListener("click", () => {
    if (!element("wheels").classList.contains("disabled-wheel")) {
        send(() => robot.releaseWheels(state.controls.wheelButton !== true));
    }
});
element("field_selector").addEventListener("change", () =>
    send(() => robot.selectField(element("field_selector").value)));
element("open_settings").addEventListener("click", () => {
    if (state && state.settings_available) location.href = robot.page("settings.html");
});
element("error_restart").addEventListener("click", () => {
    restarting = true;
    draw();
    robot.restartApp().catch(() => {}); // the program may stop before it answers
    setTimeout(() => { // still there: let the user try again
        restarting = false;
        draw();
    }, RESTART_LIMIT);
});
for (const label of document.querySelectorAll("[data-restart]")) {
    label.addEventListener("click", async () => {
        if (await askConfirm(text("Restart application") + " ?", text("Validate"), { icon: "fa-redo" })) {
            send(() => robot.restartApp());
        }
    });
}

setFullScreenButton(element("full_screen"));

let resizing = false;
let resizeAgain = false;
element("length").addEventListener("input", async () => {
    element("length_value").textContent = "\u00a0" + element("length").value;
    if (!state || !state.controls || state.controls.fieldButton !== "validate") return;
    resizeAgain = true;
    if (resizing) return; // one request at a time, the last value wins
    resizing = true;
    while (resizeAgain) {
        resizeAgain = false;
        await send(() => robot.resizeDraft(Number(element("length").value)));
    }
    resizing = false;
});

// Live channel

robot.on("connected", () => {
    setOffline(false);
    refresh().catch(() => setTimeout(() => robot.connected && refresh().catch(() => {}), 1000));
});
robot.on("disconnected", () => {
    setOffline(true);
    draw();
});
robot.on("state", (next) => setState(next).catch(() => {}));
robot.on("voltage", setVoltage);
robot.on("gps", ({ quality }) => setGps(quality));
robot.on("position", (position) => {
    if (map.addPosition(position)) loadTrack().catch(() => {});
});
robot.on("previous_track", (previous) => map.setTracks({ previous }));
robot.on("instructions", (instructions) => map.setTracks({ instructions }));
robot.on("field_draft", ({ points }) => map.setDraft(points));
robot.on("fields_changed", () => loadFields().catch(() => {}));
robot.on("statistics", showStatistics);
robot.on("notification", ({ message }) => alertFor(message));
robot.on("work_started", (data) => {
    if (data.first_point_no_extractions) alertFor(text("first_point_no_extractions"));
});

robot.connect();
