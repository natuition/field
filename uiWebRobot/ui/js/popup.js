/* Messages and questions, in the style of the page. Never alert, confirm or prompt:
   the browser may block them, and they freeze the page. */
import { hasText, text } from "./texts.js";

// Messages: a card at the top. They never cover nor block the stop button.

const REASONS = ["offline", "blocage", "alert"]; // the most serious one wins
const ICONS = { danger: "fa-exclamation", warning: "fa-exclamation-triangle", success: "fa-check", offline: "fa-wifi" };
const shown = {};
let alertTimer = null;
let drawn = null;

const notice = document.createElement("div");
notice.id = "notice";
notice.hidden = true;
notice.setAttribute("role", "alert");
notice.innerHTML = '<div class="popup__card"><span class="popup__icon"></span><p id="notice_text"></p></div>';
document.body.append(notice);

function setIcon(root, name) {
    root.querySelector(".popup__icon").innerHTML = `<i class="fas ${name}"></i>`;
}

function draw() {
    const reason = REASONS.find((name) => shown[name]);
    const { message, level } = shown[reason] || {};
    const wanted = reason ? `${reason} ${level} ${message}` : null;
    if (wanted === drawn) return;
    drawn = wanted;
    notice.hidden = !reason;
    if (!reason) return;
    notice.className = `popup--${level}` + (reason === "offline" ? " notice--offline" : "");
    setIcon(notice, ICONS[reason === "offline" ? "offline" : level]);
    notice.querySelector("p").textContent = message;
}

export function setPopup(reason, message, level = "danger") {
    shown[reason] = message ? { message, level } : null;
    draw();
}

export function alertFor(message, milliseconds = 5000) {
    clearTimeout(alertTimer);
    setPopup("alert", message);
    alertTimer = setTimeout(() => setPopup("alert", null), milliseconds);
}

/* The robot explains its refusals in English, for the logs: the user gets a text by code. */
export function alertError(error, milliseconds) {
    const key = "Refused_" + error.code;
    if (!error.status) alertFor(text("Offline"), milliseconds);
    else alertFor(text(hasText(key) ? key : "Refused"), milliseconds);
}

export function setOffline(offline) {
    if (offline) closeQuestion();
    setPopup("offline", offline ? text("Offline") : null);
}

// Questions: a real modal window, one at a time.

let question = null;

/* The robot changed meanwhile: the question no longer makes sense. */
export function closeQuestion() {
    if (question) question.close("");
}

function ask({ message, icon, level, accept, input, cancel = true }) {
    closeQuestion();
    const dialog = document.createElement("dialog");
    dialog.className = `popup popup--${level}`;
    dialog.innerHTML = `
        <form method="dialog" class="popup__card">
            <span class="popup__icon"></span>
            <p id="question_text"></p>
            <input id="question_input" type="text" maxlength="100" autocomplete="off" enterkeyhint="done">
            <div class="popup__buttons">
                <button type="button" id="question_cancel"></button>
                <button type="submit" id="question_accept" value="accept"></button>
            </div>
        </form>`;
    dialog.setAttribute("aria-labelledby", "question_text");
    setIcon(dialog, icon);
    const find = (id) => dialog.querySelector("#question_" + id);
    find("text").textContent = message;
    find("cancel").textContent = text("Cancel");
    find("accept").textContent = accept;
    if (input) find("input").placeholder = input.placeholder;
    else find("input").remove();
    find("cancel").hidden = !cancel;
    find("cancel").addEventListener("click", () => dialog.close(""));
    dialog.addEventListener("click", (event) => {
        if (event.target === dialog) dialog.close(""); // outside the card
    });

    return new Promise((resolve) => {
        dialog.addEventListener("close", () => {
            const accepted = dialog.returnValue === "accept";
            if (question === dialog) question = null;
            const value = input ? find("input").value.trim() : true;
            dialog.remove();
            resolve(accepted ? value : null);
        });
        question = dialog;
        document.body.append(dialog);
        dialog.showModal();
        find(input ? "input" : cancel ? "cancel" : "accept").focus();
    });
}

/* true, or null when refused */
export function askConfirm(message, accept, { icon = "fa-question", level = "success", cancel } = {}) {
    return ask({ message, accept, icon, level, cancel });
}

/* The text, empty if nothing was typed, or null when refused */
export function askText(message, accept, placeholder) {
    return ask({ message, accept, icon: "fa-pen", level: "success", input: { placeholder } });
}
