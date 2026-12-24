import { robot } from "./robot-client.js";
import { spareHeight } from "./screen.js";

const PERIOD = 200;
const FINAL_ZEROS = 3; // the robot must not miss the end of a move

let stick = null;
let enabled = false;
let zerosToSend = 0;
let held = false; // ignore the stick until it comes back to the centre

function canvas() { return document.getElementById("canvas_joystick"); }

/* Room left once the length control, often hidden, is shown: the stick is built only once. */
function availableSize() {
    const control = document.getElementById("length_control");
    const hidden = control.classList.contains("display-none");
    control.classList.remove("display-none");
    const size = document.getElementById("joystick").clientHeight - spareHeight();
    control.classList.toggle("display-none", hidden);
    return size;
}

/* The stick takes the size of its container, so it can only be built once visible. */
export function showJoystick() {
    if (stick) return;
    const size = availableSize();
    if (size <= 0) return;
    stick = new JoyStick("joystick", {
        title: "canvas_joystick", autoReturnToCenter: true, width: size, height: size });
    // joy.js does not know touchcancel: the stick would stay pushed
    canvas().addEventListener("touchcancel", () => canvas().dispatchEvent(new Event("touchend")));
    canvas().classList.toggle("disable", !enabled);
    setInterval(send, PERIOD);
}

export function enableJoystick(value) {
    if (enabled && !value) held = true;
    enabled = value;
    if (stick) canvas().classList.toggle("disable", !value);
}

function send() {
    let x = Number(stick.GetX());
    let y = Number(stick.GetY());
    if (x === 0 && y === 0) held = false;
    if (held || !enabled || document.hidden) x = y = 0;
    if (x !== 0 || y !== 0) zerosToSend = FINAL_ZEROS;
    else if (zerosToSend === 0) return;
    else zerosToSend -= 1;
    robot.joystick(Math.trunc(-x), Math.trunc(y));
}

document.addEventListener("visibilitychange", () => {
    if (!document.hidden || !stick) return;
    held = true;
    if (zerosToSend > 0) robot.joystick(0, 0);
});
