/* One popup, several reasons to show it: the most serious one wins. */
import { text } from "./texts.js";

const REASONS = ["offline", "blocage", "alert"];
const shown = {};
let alertTimer = null;

function draw() {
    const reason = REASONS.find((name) => shown[name]);
    const popup = document.getElementById("popup_modal");
    popup.style.display = reason ? "block" : "none";
    if (!reason) return;
    document.getElementById("popup_modal_alert").className = "alert " + shown[reason].level;
    document.getElementById("popup_modal_text").textContent = shown[reason].message;
}

export function setPopup(reason, message, level = "alert-danger") {
    shown[reason] = message ? { message, level } : null;
    draw();
}

export function alertFor(message, milliseconds = 5000) {
    clearTimeout(alertTimer);
    setPopup("alert", message);
    alertTimer = setTimeout(() => setPopup("alert", null), milliseconds);
}

export function setOffline(offline) {
    setPopup("offline", offline ? text("Offline") : null);
}
