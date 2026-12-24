/* Height really visible, and full screen. */
import { text } from "./texts.js";
import { askConfirm } from "./popup.js";

// An iPhone gives no full screen to pages, only to those opened from the home screen.
const iphone = /iPhone|iPod/.test(navigator.userAgent);
const installed = navigator.standalone === true || matchMedia("(display-mode: standalone)").matches;

// The bars of a phone browser hide and come back while scrolling. On iPhone, a height of 100 %
// does not follow them: the buttons at the bottom would stay in the middle of nowhere.
let smallest = Infinity;

/* Opened from the home screen there is no bar, and an iPhone may leave its status bar out of innerHeight. */
function fit() {
    if (innerHeight > innerWidth) smallest = Math.min(smallest, innerHeight);
    document.documentElement.style.setProperty("--screen-height", installed ? "100vh" : innerHeight + "px");
}

addEventListener("resize", fit);
if (window.visualViewport) visualViewport.addEventListener("resize", fit);
fit();

/* Room that disappears when the bars of the browser come back */
export function spareHeight() {
    return Math.max(0, innerHeight - smallest);
}

export function setFullScreenButton(button) {
    if (installed || !document.fullscreenEnabled && !iphone) return;
    button.classList.remove("display-none");
    button.addEventListener("click", () => {
        if (!document.fullscreenEnabled) {
            askConfirm(text("Full_screen_iphone"), "OK", { icon: "fa-expand", cancel: false });
        } else if (document.fullscreenElement) {
            document.exitFullscreen();
        } else {
            document.documentElement.requestFullscreen().catch(() => {});
        }
    });
    document.addEventListener("fullscreenchange", () =>
        button.classList.toggle("active", Boolean(document.fullscreenElement)));
}
