import { robot } from "./robot-client.js";
import { alertFor } from "./popup.js";
import { text } from "./texts.js";

const BOXES = ["opencover", "XY", "Z", "camera", "closecover", "wheelsStraight"];
const element = (id) => document.getElementById(id);

let cameraReady = false;
let cameraTimer = null;
let sent = false;
let powered = false;
let strategies = null;

function draw() {
    const button = element("checkbutton");
    const ready = powered && cameraReady && BOXES.every((id) => element(id).checked);
    button.classList.toggle("active", sent);
    button.classList.toggle("disabled", !sent && !ready);
    button.disabled = sent || !ready;
    element("AI_selector").disabled = sent;
}

async function lookForCamera() {
    let address;
    try {
        address = robot.url((await robot.state()).camera_url);
    } catch (error) {
        return; // tried again in one second
    }
    const image = new Image();
    image.onload = () => {
        if (cameraReady) return;
        cameraReady = true;
        clearInterval(cameraTimer);
        cameraTimer = null;
        element("frameCam").src = address;
        element("no_cam").classList.add("display-none");
        draw();
    };
    image.src = address;
}

export function openChecklist() {
    sent = cameraReady = false;
    strategies = null;
    for (const id of BOXES) element(id).checked = false;
    element("no_cam").classList.remove("display-none");
    element("frameCam").src = "../static/loading.gif";
    lookForCamera();
    cameraTimer = cameraTimer || setInterval(lookForCamera, 1000);
}

export function closeChecklist() {
    clearInterval(cameraTimer);
    cameraTimer = null;
    element("frameCam").removeAttribute("src"); // ends the video stream
}

export function drawChecklist(state, voltage) {
    powered = Boolean(voltage) && voltage.status === "ok";
    sent = state.busy === "checklist";
    const list = JSON.stringify([state.language, state.checklist.strategies]);
    if (list !== strategies) {
        strategies = list;
        const title = new Option(text("Choose_AI"));
        title.disabled = true;
        const options = state.checklist.strategies.map((name) => new Option(name, name));
        element("AI_selector").replaceChildren(title, ...options);
        if (options.length) element("AI_selector").selectedIndex = 1;
        if (state.checklist.prechecked) for (const id of BOXES) element(id).checked = true;
    }
    draw();
}

for (const id of BOXES) element(id).addEventListener("click", draw);

element("checkbutton").addEventListener("click", async () => {
    sent = true;
    draw();
    try {
        await robot.validateChecklist(element("AI_selector").value);
    } catch (error) {
        sent = false;
        draw();
        alertFor(error.message);
    }
});
