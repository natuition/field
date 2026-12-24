import { robot } from "./robot-client.js";
import { loadTexts, text, translate } from "./texts.js";
import { alertError, askConfirm, setOffline } from "./popup.js";
import "./screen.js";

const CHECK = '<path d="M10.97 4.97a.75.75 0 0 1 1.07 1.05l-3.99 4.99a.75.75 0 0 1-1.08.02L4.324 8.384a.75.75 0 1 1 1.06-1.06l2.094 2.093 3.473-4.425a.267.267 0 0 1 .02-.022z"/>';
const DOT = '<circle cx="8.5" cy="8" r="4" fill="#47a857" />';
const CARET = '<svg xmlns="http://www.w3.org/2000/svg" width="16" height="16" fill="#9ca2b4" viewBox="0 0 16 16"><path d="M7.247 11.14L2.451 5.658C1.885 5.013 2.345 4 3.204 4h9.592a1 1 0 0 1 .753 1.659l-4.796 5.48a1 1 0 0 1-1.506 0z"></path></svg>';
const GREEN = [71, 168, 87], RED = [234, 40, 40], WHITE = [255, 255, 255];

const root = document.getElementById("settings");
const readers = {}; // id -> function that reads the value on the page
const buttons = [];

/* Built from constants and text keys only: values from the robot use properties. */
function html(source) {
    const template = document.createElement("template");
    template.innerHTML = source.trim();
    return template.content.firstElementChild;
}

function box(item) {
    const node = html(`<div class="checkbox"><label class="checkbox__item">
        <p class="checkbox__item--title unselectable"></p><input type="checkbox">
        <span class="checkmark"><svg xmlns="http://www.w3.org/2000/svg" width="22" height="22" fill="#47a857"
        viewBox="0 0 16 16">${item.type === "radio" ? DOT : CHECK}</svg></span></label></div>`);
    const input = node.querySelector("input");
    node.querySelector("p").dataset.text = item.label;
    input.id = item.id;
    input.checked = item.value;
    readers[item.id] = () => input.checked;
    if (item.type === "radio") node.style.marginTop = "0";
    return node;
}

function radioGroup(items) {
    const title = html('<div class="checklist__select--title" style="margin-bottom: 0"></div>');
    title.dataset.text = items[0].group_label;
    const group = html('<div class="radio_ckeckbox" style="grid-template-columns: 50% 50%"></div>');
    group.append(...items.map(box));
    const inputs = [...group.querySelectorAll("input")];
    for (const input of inputs) {
        input.addEventListener("click", (event) => {
            if (!input.checked) event.preventDefault(); // one choice always stays on
            else inputs.forEach((other) => { other.checked = other === input; });
        });
    }
    return [title, group];
}

function slider(item) {
    const node = html(`<div class="ruler__main--assets" style="margin-top:10px;">
        <div class="ruler__assets--title"><p></p><span style="text-align: center; width: auto"></span></div>
        <div class="ruler__assets--line"><input type="range"></div></div>`);
    const input = node.querySelector("input"), value = node.querySelector("span");
    node.querySelector("p").dataset.text = item.label;
    Object.assign(input, { id: item.id, min: item.min, max: item.max, step: item.step });
    input.value = item.value;
    // Outside the bounds the slider would silently change the value of the robot
    let current = item.value;
    value.textContent = current;
    input.addEventListener("input", () => {
        current = Number(input.value);
        value.textContent = current;
    });
    readers[item.id] = () => current;
    return node;
}

function select(item) {
    const node = html(`<div class="checklist__select"><div class="checklist__select--title"></div>
        <div class="checklist__select--role"><select></select>${CARET}</div></div>`);
    node.querySelector("div").dataset.text = item.label;
    const list = node.querySelector("select");
    list.id = item.id;
    list.append(...item.options.map((option) => new Option(option, option)));
    list.value = item.value;
    readers[item.id] = () => list.value;
    return node;
}

function button(id, label, color, action) {
    const node = html(`<button class="setting_btn unselectable"><span class="submit"></span>
        <span class="loading"><i class="fas fa-sync-alt fa-spin"></i></span>
        <span class="check"><i class="fas fa-check scale"></i></span></button>`);
    node.id = id;
    node.querySelector(".submit").dataset.text = label;
    node.style.setProperty("background-color", `rgb(${color})`, "important");
    node.style.setProperty("box-shadow", `0px 4px 14px 0px rgba(${color}, 0.6)`, "important");
    if (color === WHITE) {
        node.style.border = "1px solid rgb(71, 168, 87)";
        node.style.color = "#778493";
    }
    node.addEventListener("click", action);
    buttons.push(node);
    return node;
}

function row(...nodes) {
    const node = html('<div class="setting--button"></div>');
    node.append(...nodes);
    return node;
}

function back() { location.href = robot.page("index.html"); }

async function restart() {
    if (!await askConfirm(text("Restart application") + " ?", text("Validate"), { icon: "fa-redo" })) return;
    robot.restartApp().then(() => setTimeout(back, 3000), (error) => alertError(error));
}

async function save() {
    const saving = document.getElementById("save");
    const changes = {};
    for (const id in readers) if (readers[id]() !== initial[id]) changes[id] = readers[id]();
    for (const node of buttons) {
        node.disabled = true;
        if (node !== saving) node.classList.add("disabled");
    }
    saving.classList.add("active");
    try {
        if (Object.keys(changes).length) await robot.saveSettings(changes);
        saving.classList.add("finished");
        setTimeout(back, 1000);
    } catch (error) {
        saving.classList.remove("active");
        for (const node of buttons) {
            node.disabled = false;
            node.classList.remove("disabled");
        }
        alertError(error);
    }
}

const initial = {};

function build(groups) {
    for (const group of groups) {
        const section = html('<section class="setting__category"><h1 class="setting__category--title unselectable"></h1></section>');
        section.querySelector("h1").dataset.text = group.label;
        const radios = group.items.filter((item) => item.type === "radio");
        for (const item of group.items) {
            initial[item.id] = item.value;
            if (item.type === "radio") {
                if (item === radios[0]) section.append(...radioGroup(radios));
            } else {
                section.append({ checkbox: box, slider, select }[item.type](item));
            }
        }
        if (group.id === "other") {
            const open = (name) => () => { window.top.location.href = robot.legacyPage(name); };
            section.append(
                row(button("calibrate", "Calibrate", WHITE, open("calibrate")),
                    button("actuator_screening", "Actuator screening", WHITE, open("actuator_screening"))),
                // Like the legacy page: both restart the application only
                row(button("restart_app", "Restart application", WHITE, restart),
                    button("restart_robot", "Restart robot", WHITE, restart)));
        }
        root.append(section);
    }
    root.append(row(button("save", "Save", GREEN, save), button("cancel", "Cancel", RED, back)));
    translate(root);
}

async function open() {
    const state = await robot.state();
    if (!state.settings_available) return back();
    await loadTexts(state.language);
    for (const label of document.querySelectorAll("[data-serial]")) label.textContent = state.serial_number;
    build((await robot.settings()).groups);
    return undefined;
}

open().catch(() => setOffline(true));
