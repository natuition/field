import { text } from "./texts.js";

let chart = null;
let timer = null;
let startTime = null;

function createChart() {
    const shades = [[71, 168], [61, 138], [51, 108], [41, 78], [31, 48], [21, 18]];
    chart = new Chart(document.getElementById("pieChart").getContext("2d"), {
        type: "doughnut",
        data: {
            labels: [], datasets: [{
                data: [],
                borderColor: shades.map(() => "rgba(0, 0, 0, 1)"),
                backgroundColor: shades.map(([red, green]) => `rgba(${red}, ${green}, 87, 0.7)`),
            }],
        },
        options: {
            legend: { display: false },
            plugins: {
                doughnutlabel: {
                    labels: [{ text: "Total : ", font: { size: 20 } },
                        { text: "0", font: { size: 25, weight: "bold" } }],
                },
            },
        },
    });
}

function showTime() {
    if (startTime === null) return;
    const seconds = Math.max(0, Math.floor((Date.now() - startTime) / 1000));
    document.getElementById("workTimeValue").textContent =
        [seconds / 3600 % 24, seconds / 60 % 60, seconds % 60]
            .map((value) => String(Math.floor(value)).padStart(2, "0")).join(":");
}

export function showStatistics(data) {
    if (!chart) createChart();
    startTime = new Date(data.time) - (data.previous_sessions_working_time || 0) * 1000;
    if (!timer) timer = setInterval(showTime, 1000);
    showTime();

    const names = Object.keys(data.weeds || {});
    const counts = names.map((name) => data.weeds[name]);
    const labels = names.map((name) => text(name.replace(/\s+/g, "")));
    const plants = document.getElementById("plants");
    plants.replaceChildren(...names.map((name, index) => {
        const line = document.createElement("div");
        const label = document.createElement("p");
        const count = document.createElement("span");
        line.className = "status__bottom--" + (index + 1);
        count.textContent = counts[index];
        label.append(labels[index] + ":", count);
        line.append(label);
        return line;
    }));
    chart.data.datasets[0].data = counts;
    chart.data.labels = labels;
    chart.options.plugins.doughnutlabel.labels[1].text =
        counts.reduce((total, count) => total + count, 0) + " ";
    chart.update();
}

export function clearStatistics() {
    startTime = null;
    document.getElementById("workTimeValue").textContent = "00:00:00";
    document.getElementById("plants").replaceChildren();
    if (!chart) return;
    chart.data.datasets[0].data = [];
    chart.data.labels = [];
    chart.options.plugins.doughnutlabel.labels[1].text = "0 ";
    chart.update();
}
