import { robot } from "./robot-client.js";

let texts = {};
let language = null;

const decoder = document.createElement("textarea");

/* The texts may hold entities such as &nbsp; but never tags */
export function text(key) {
    if (!(key in texts)) return key;
    decoder.innerHTML = texts[key];
    return decoder.value;
}

export function hasText(key) { return key in texts; }

export async function loadTexts(wanted) {
    if (wanted === language) return false;
    texts = (await robot.texts(wanted)).texts;
    language = wanted;
    document.documentElement.lang = wanted;
    translate(document);
    return true;
}

export function translate(root) {
    for (const element of root.querySelectorAll("[data-text]")) {
        element.textContent = text(element.dataset.text);
    }
    for (const element of root.querySelectorAll("[data-label]")) {
        element.setAttribute("aria-label", text(element.dataset.label));
    }
}
