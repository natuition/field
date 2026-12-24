/* On a computer, the page is shown inside phone.html, at the real size of a phone. */
if (window.top === window && matchMedia("(hover: hover) and (pointer: fine)").matches) {
    location.replace("phone.html" + location.search);
}
