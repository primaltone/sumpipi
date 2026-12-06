"use strict";

const API = "/api/v1";
const LOCAL_ZONE = "America/New_York";
const $ = id => document.getElementById(id);

let waterThresholdSettings = {
    high_water_in: 12.5, critical_water_in: 16,
    high_enabled: true, critical_enabled: true
};

function waterThresholds() {
    return [
        {value: waterThresholdSettings.high_water_in, color: "#efb34f",
            enabled: waterThresholdSettings.high_enabled},
        {value: waterThresholdSettings.critical_water_in, color: "#f16e75",
            enabled: waterThresholdSettings.critical_enabled}
    ].filter(threshold => threshold.enabled);
}

function setWaterThresholds(settings) {
    if (!Number.isFinite(settings?.high_water_in)
        || !Number.isFinite(settings?.critical_water_in)) return;

    const changed = Object.keys(waterThresholdSettings).some(
        key => settings[key] !== waterThresholdSettings[key]);
    waterThresholdSettings = Object.fromEntries(Object.keys(waterThresholdSettings)
        .map(key => [key, settings[key]]));

    for (const type of ["high", "critical"]) {
        const threshold = settings[type + "_water_in"];
        const enabled = settings[type + "_enabled"];
        const mark = $("tank-" + type + "-threshold");
        mark.hidden = !enabled;
        mark.style.bottom = (threshold / 21 * 100) + "%";
        mark.firstElementChild.textContent = threshold + '"';
        setText("legend-" + type + "-threshold", enabled ? threshold + '"' : "Disabled");
        setText("settings-" + type + "-threshold", threshold + " in" + (enabled ? "" : " (disabled)"));
    }

    if (changed) window.dispatchEvent(new Event("sumppi-thresholds-changed"));
}

async function refreshWaterThresholds() {
    try {
        const configuration = await api("/alarms/configuration");
        setWaterThresholds(configuration.alarms);
    } catch {
        // Keep the most recently loaded thresholds if the endpoint is unavailable.
    }
}

function dashboardPreferences() {
    try {
        return JSON.parse(
            localStorage.getItem("sumppi.preferences.v1")
            || "{}"
        ) || {};
    } catch {
        return {};
    }
}

function automaticRefresh(callback, milliseconds) {
    return setInterval(() => {
        if (dashboardPreferences().liveRefresh !== "disabled") {
            callback();
        }
    }, milliseconds);
}


function setText(id, value) {
    $(id).textContent = value ?? "--";
}

function number(value, digits = 1) {
    if (value === null || value === undefined) return "--";

    const n = Number(value);

    if (!Number.isFinite(n)) return "--";

    return n.toLocaleString("en-US", {
        minimumFractionDigits: digits,
        maximumFractionDigits: digits
    });
}

function integerString(value) {
    try {
        return BigInt(value).toLocaleString("en-US");
    } catch {
        return "--";
    }
}

async function api(path, parameters = {}) {
    const query = new URLSearchParams(parameters);
    const suffix = query.size ? `?${query}` : "";

    const response = await fetch(
        `${API}${path}${suffix}`,
        {
            cache: "no-store",
            signal: AbortSignal.timeout(8000)
        }
    );

    if (!response.ok) {
        throw new Error(`HTTP ${response.status}`);
    }

    const result = await response.json();

    if (result.schema_version !== 1) {
        throw new Error("Unsupported API schema");
    }

    return result;
}

function connection(status, message) {
    $("connection-dot").className =
        `status-dot ${status}`;

    setText("connection-status", message);
}

const lastGood = {};

function retainedReading(key, sensor, values) {
    const storageKey = `sumppi.last-good.${key}`;

    if (values && Number.isFinite(sensor.age_seconds)) {
        const sample = {
            values,
            readAt: Date.now() - Math.max(0, sensor.age_seconds) * 1000
        };
        lastGood[key] = sample;

        try {
            localStorage.setItem(storageKey, JSON.stringify(sample));
        } catch {
            // The current page can still retain the reading.
        }
    } else if (!lastGood[key]) {
        try {
            const stored = JSON.parse(localStorage.getItem(storageKey));
            const fieldCount = key === "water" ? 1 : 2;
            if (Array.isArray(stored?.values)
                && stored.values.length === fieldCount
                && stored.values.every(Number.isFinite)
                && Number.isFinite(stored.readAt)) {
                lastGood[key] = stored;
            }
        } catch {
            // Storage may be unavailable or contain an invalid entry.
        }
    }

    return lastGood[key];
}

function sensorAge(sample) {
    if (!sample) return "No good reading available";

    const seconds = Math.max(0, Math.floor((Date.now() - sample.readAt) / 1000));
    return `Updated ${seconds} seconds ago`;
}

function renderWater(sensor) {
    const data = sensor?.data;
    const height = data?.water_height_in ?? data?.height_in ?? data?.water_height;
    const numeric = Number.isFinite(height);
    const suspect = sensor?.measurement_quality === "suspect"
        || (numeric && (height < 0 || height >= 32));
    const healthy = sensor?.status === "ok" && numeric && !suspect;
    const usable = (healthy || sensor?.status === "stale") && numeric && !suspect;
    const sample = retainedReading("water", sensor, usable ? [height] : null);
    const displayed = sample?.values[0];

    setText("water-height", number(displayed, 2));
    $("tank-water").style.height = Number.isFinite(displayed)
        ? `${Math.max(0, Math.min(100, displayed / 21 * 100))}%`
        : "0%";

    let message = "Sensor offline";
    let style = "warning";

    if (sensor?.status === "ok" && suspect) {
        message = "Suspect measurement";
    } else if (healthy && waterThresholdSettings.critical_enabled
        && height >= waterThresholdSettings.critical_water_in) {
        message = "Above critical threshold";
        style = "error";
    } else if (healthy && waterThresholdSettings.high_enabled
        && height >= waterThresholdSettings.high_water_in) {
        message = "Above high-water threshold";
    } else if (healthy) {
        message = "Below alarm thresholds";
        style = "good";
    }

    $("water-status").className = style;
    setText("water-status", message);
    setText("water-updated", sensorAge(sample));
    return healthy;
}

function renderEnvironment(sensor) {
    const data = sensor?.data;
    const temperature = data?.temperature_f ?? data?.temperature;
    const humidity = data?.humidity_percent ?? data?.humidity_pct ?? data?.humidity;
    const valid = Number.isFinite(temperature) && Number.isFinite(humidity)
        && humidity >= 0 && humidity <= 100;
    const healthy = sensor?.status === "ok" && valid;
    const usable = valid && (healthy || sensor?.status === "stale");
    const sample = retainedReading("environment", sensor,
        usable ? [temperature, humidity] : null);

    setText("temperature", number(sample?.values[0], 1));
    setText("humidity", number(sample?.values[1], 1));
    $("environment-status").className =
        healthy ? "sensor-status good" : "sensor-status warning";
    setText("environment-status", healthy ? "Sensor healthy" : "Sensor offline");
    setText("environment-updated", sensorAge(sample));
    return healthy;
}

let liveBusy = false;

async function refreshLive() {
    if (liveBusy) return;
    liveBusy = true;

    try {
        const result = await api("/live");

        const sump = result.sump ?? result.water
            ?? result.sensors?.sump
            ?? result.sensors?.water;

        const environment = result.environment
            ?? result.sensors?.environment;

        const waterHealthy = renderWater(sump);
        const environmentHealthy = renderEnvironment(environment);
        const healthy = waterHealthy && environmentHealthy;

        connection(
            healthy ? "ok" : "warning",
            healthy ? "Connected" : "Data degraded"
        );

    } catch {
        connection("error", "Connection unavailable");
        renderWater(null);
        renderEnvironment(null);

    } finally {
        liveBusy = false;
    }
}


let lastCycleEpoch = null;

function updateCycleElapsed() {
    if (lastCycleEpoch === null) return;

    let seconds = Math.max(
        0, Math.floor(Date.now() / 1000 - lastCycleEpoch)
    );

    const days = Math.floor(seconds / 86400);
    seconds %= 86400;

    const hours = Math.floor(seconds / 3600);
    seconds %= 3600;

    const minutes = Math.floor(seconds / 60);
    seconds %= 60;

    setText("last-cycle-elapsed",
        (days ? `${days}d ` : "")
        + `${hours}h ${minutes}m ${seconds}s`
    );
}

async function refreshStatistics() {
    try {
        const result = await api("/live");
        const sump = result.sump;

        if (sump?.status !== "ok") {
            throw new Error("Device counters unavailable");
        }

        const cycles = sump.data.pump_cycles;
        const runtime = Number(
            sump.data.pump_runtime_seconds
        );

        setText("lifetime-cycles", integerString(cycles));

        setText("lifetime-hours",
            number(runtime / 3600, 2)
        );

        setText("average-cycle",
            Number(cycles) > 0
                ? number(runtime / Number(cycles), 2)
                : "--"
        );

        const runtimeAvailable =
            sump.data.pump_runtime_seconds != null
            && Number.isFinite(runtime)
            && runtime >= 0;

        setText("lifetime-gallons",
            runtimeAvailable
                ? integerString(Math.round(runtime * 34 / 60))
                : "--"
        );

        setText("pump-statistics-source", "");
        $("pump-statistics-source").hidden = true;

    } catch {
        setText("lifetime-cycles", "--");
        setText("lifetime-hours", "--");
        setText("average-cycle", "--");
        setText("lifetime-gallons", "--");
        $("pump-statistics-source").hidden = false;
        setText("pump-statistics-source",
            "Device counters unavailable"
        );
    }

    try {
        const response = await fetch(
            "/index.php?last_cycle=1",
            {
                cache: "no-store",
                signal: AbortSignal.timeout(8000)
            }
        );

        if (!response.ok) throw new Error("HTTP error");

        const result = await response.json();
        const cycle = result.last_cycle;

        if (!cycle) throw new Error("No cycle data");

        const epoch = Number(
            cycle.epoch
            ?? cycle.timestamp_epoch
            ?? cycle.completed_epoch
            ?? cycle.completion_epoch
        );

        const duration = cycle.duration_seconds
            ?? cycle.duration_sec
            ?? cycle.duration_s
            ?? cycle.duration
            ?? cycle.runtime_seconds;

        const gallons = cycle.estimated_gallons
            ?? cycle.gallons
            ?? cycle.volume_gallons
            ?? (duration != null
                ? Number(duration) * 34 / 60
                : null);

        const timestamp = cycle.timestamp
            ?? cycle.completed_at
            ?? cycle.completion_time;

        lastCycleEpoch = Number.isFinite(epoch)
            && epoch > 0 ? epoch : null;

        setText("last-cycle-time",
            timestamp ?? (
                lastCycleEpoch !== null
                ? new Date(lastCycleEpoch * 1000)
                    .toLocaleString("en-US", {
                        timeZone: LOCAL_ZONE
                    })
                : "--"
            )
        );

        setText("last-cycle-duration",
            duration != null
                ? `${number(duration, 2)} s`
                : "--"
        );

        setText("last-cycle-gallons",
            gallons != null
                ? `${number(gallons, 2)} gal`
                : "--"
        );

        updateCycleElapsed();

        setText("last-cycle-status", "");
        $("last-cycle-status").hidden = true;

    } catch {
        lastCycleEpoch = null;
        setText("last-cycle-elapsed", "--");
        setText("last-cycle-time", "--");
        setText("last-cycle-duration", "--");
        setText("last-cycle-gallons", "--");
        $("last-cycle-status").hidden = false;
        setText("last-cycle-status",
            "Last cycle data unavailable"
        );
    }
}

setInterval(updateCycleElapsed, 1000);

const SVG_NS = "http://www.w3.org/2000/svg";

function svgElement(tag, attributes, text) {
    const element = document.createElementNS(SVG_NS, tag);

    for (const [key, value] of Object.entries(attributes)) {
        element.setAttribute(key, String(value));
    }

    if (text !== undefined) element.textContent = text;

    return element;
}

// Report the selected horizontal interval as fractions of the plotting area.
function bindChartRangeSelection(svg, bounds, select, reset) {
    const {left, right, top, bottom} = bounds;
    const selection = svgElement("rect", {
        y: top,
        height: bottom - top,
        class: "chart-range-selection",
        visibility: "hidden",
        "pointer-events": "none"
    });
    svg.classList.add("chart-range-selectable");
    svg.append(selection);

    let drag = null;

    function position(event) {
        const matrix = svg.getScreenCTM();
        return matrix && new DOMPoint(event.clientX, event.clientY)
            .matrixTransform(matrix.inverse());
    }

    function inside(point) {
        return point && point.x >= left && point.x <= right
            && point.y >= top && point.y <= bottom;
    }

    function interval(event) {
        const point = position(event);
        if (!point || Math.abs(event.clientX - drag.clientX) < 6) return null;
        const end = Math.min(right, Math.max(left, point.x));
        return [Math.min(drag.x, end), Math.max(drag.x, end)];
    }

    function clear() {
        if (!drag) return;
        const {id} = drag;
        drag = null;
        selection.setAttribute("visibility", "hidden");
        if (svg.hasPointerCapture(id)) svg.releasePointerCapture(id);
    }

    svg.addEventListener("pointerdown", event => {
        if (drag || event.pointerType !== "mouse" || event.button !== 0) return;
        const point = position(event);
        if (!inside(point)) return;
        drag = {id: event.pointerId, x: point.x, clientX: event.clientX};
        svg.setPointerCapture(event.pointerId);
    });

    svg.addEventListener("pointermove", event => {
        if (drag?.id !== event.pointerId) return;
        const range = interval(event);
        selection.setAttribute("visibility", range ? "visible" : "hidden");
        if (!range) return;
        selection.setAttribute("x", range[0]);
        selection.setAttribute("width", range[1] - range[0]);
    });

    svg.addEventListener("pointerup", event => {
        if (drag?.id !== event.pointerId) return;
        const range = interval(event);
        clear();
        if (range) select(...range.map(x => (x - left) / (right - left)));
    });

    for (const type of ["pointercancel", "lostpointercapture"]) {
        svg.addEventListener(type, event => {
            if (drag?.id === event.pointerId) clear();
        });
    }

    svg.addEventListener("dblclick", event => {
        if (event.sourceCapabilities?.firesTouchEvents
            || !inside(position(event))) return;
        reset();
    });
}

function graphDateLabel(epoch, span, dateOnly = false) {
    const day = 86400;
    const options = {
        timeZone: dateOnly ? "UTC" : LOCAL_ZONE
    };

    if (!dateOnly && span <= day) {
        Object.assign(options, {
            hour: "numeric",
            minute: "2-digit"
        });
    } else if (span <= 90 * day) {
        Object.assign(options, {
            month: "short",
            day: "numeric"
        });
    } else if (span <= 730 * day) {
        Object.assign(options, {
            month: "short",
            year: "numeric"
        });
    } else {
        options.year = "numeric";
    }

    return new Date(epoch * 1000)
        .toLocaleString("en-US", options);
}

function measurementRangeControl(checked, onChange) {
    const label = document.createElement("label");
    const input = document.createElement("input");
    input.type = "checkbox";
    input.checked = checked;
    input.addEventListener("change", () => {
        onChange(input.checked);
    });
    label.append(input, " Show measurement range");
    return label;
}

let dashboardShowMeasurementRange = false;

function renderWaterChart(points, start, end) {
    const container = $("water-chart");
    container.replaceChildren();

    const observed = points.filter(
        p => p.selected_count > 0
        && Number.isFinite(p.average_in)
    );

    if (!observed.length) {
        container.textContent =
            "No water observations available for this range.";
        return;
    }

    const width = 1000;
    const height = 250;
    const left = 50;
    const right = 20;
    const top = 15;
    const bottom = 35;

    container.append(measurementRangeControl(
        dashboardShowMeasurementRange,
        checked => {
            dashboardShowMeasurementRange = checked;
            renderWaterChart(points, start, end);
        }
    ));

    const maximum = Math.max(
        21,
        ...observed.flatMap(p =>
            dashboardShowMeasurementRange
                ? [p.average_in, p.max_in]
                : [p.average_in]
        ).filter(Number.isFinite)
    );

    const x = epoch =>
        left + (epoch - start) / (end - start)
        * (width - left - right);

    const y = value =>
        height - bottom - value / maximum
        * (height - top - bottom);

    const svg = svgElement("svg", {
        viewBox: `0 0 ${width} ${height}`,
        role: "img",
        "aria-label": "Historical water level chart"
    });

    const thresholdColors = new Map(waterThresholds().map(({value, color}) => [value, color]));
    for (const level of [...new Set([0, 7, 21, ...thresholdColors.keys()])].sort((a, b) => a - b)) {
        svg.append(svgElement("line", {
            x1: left, x2: width - right,
            y1: y(level), y2: y(level),
            stroke: thresholdColors.get(level) ?? "#25354b",
            "stroke-dasharray": thresholdColors.has(level) ? "5 4" : "0"
        }));

        svg.append(svgElement("text", {
            x: left - 8,
            y: y(level) + 4,
            "text-anchor": "end",
            fill: "#91a4bb",
            "font-size": 12
        }, `${level}"`));
    }

    let line = "";
    let previous = false;

    for (const point of points) {
        if (!point.selected_count
            || !Number.isFinite(point.average_in)) {
            previous = false;
            continue;
        }

        const px = x(
            (point.start_epoch + point.end_epoch) / 2
        );

        if (dashboardShowMeasurementRange
            && Number.isFinite(point.min_in)
            && Number.isFinite(point.max_in)) {
            svg.append(svgElement("line", {
                x1: px, x2: px,
                y1: y(point.min_in),
                y2: y(point.max_in),
                stroke: "#4db6ed",
                "stroke-opacity": .30
            }));
        }

        line += `${previous ? "L" : "M"}`
            + `${px} ${y(point.average_in)} `;

        previous = true;
    }

    svg.append(svgElement("path", {
        d: line,
        fill: "none",
        stroke: "#4db6ed",
        "stroke-width": 1.7
    }));

    for (let i = 0; i <= 7; i++) {
        const epoch = start + (end - start) * i / 7;

        const label = graphDateLabel(
            epoch, end - start
        );

        svg.append(svgElement("text", {
            x: x(epoch),
            y: height - 10,
            "text-anchor": "middle",
            fill: "#91a4bb",
            "font-size": 11
        }, label));
    }

    container.append(svg);
}

async function refreshWaterHistory() {
    const end = Math.floor(Date.now() / 1000);
    const start = end - 7 * 86400;

    try {
        const result = await api("/water", {
            start: new Date(start * 1000).toISOString()
                .replace(".000", ""),
            end: new Date(end * 1000).toISOString()
                .replace(".000", ""),
            resolution: "1h",
            quality: "valid"
        });

        renderWaterChart(result.points, start, end);

        const count = result.points.filter(
            p => p.selected_count > 0
        ).length;

        const message = count === 0
            ? "No historical water measurements available."
            : count < result.points.length
                ? "Some historical measurements are unavailable."
                : "";

        setText("water-chart-status", message);
        $("water-chart-status").hidden = !message;

    } catch {
        $("water-chart").replaceChildren();

        $("water-chart-status").hidden = false;
        setText("water-chart-status",
            "Historical water data unavailable"
        );
    }
}


async function refreshForecast() {
    await precipitationForecast.refresh("overview");
}

const titles = {
    water: "Water Level",
    pump: "Pump Activity",
    environment: "Environment",
    weather: "Weather",
    correlation: "Correlation",
    events: "Events & Maintenance",
    "alarm-configuration": "Alarm Configuration",
    system: "System & Data",
    settings: "Settings"
};

function dashboardPage() {
    const requested = location.hash.slice(1);
    if (requested === "weather-forecast-panel") return "weather";
    return Object.hasOwn(titles, requested) ? requested : "overview";
}

function navigate() {
    const page = dashboardPage();

    $("overview").hidden = page !== "overview";
    $("detail-page").hidden = page === "overview";

    setText("detail-title", titles[page] ?? "");

    for (const link of document.querySelectorAll(
        ".navigation a"
    )) {
        link.classList.toggle(
            "active",
            link.getAttribute("href") === `#${page}`
        );
    }
}

function updateClock() {
    setText("dashboard-clock",
        new Date().toLocaleString("en-US", {
            timeZone: LOCAL_ZONE,
            dateStyle: "medium",
            timeStyle: "medium"
        })
    );
}

window.addEventListener("hashchange", navigate);

navigate();
updateClock();

refreshWaterThresholds();
window.addEventListener("sumppi-thresholds-changed", () => {
    if (dashboardPage() === "overview") {
        refreshWaterHistory();
        refreshLive();
    }
});
refreshLive();
refreshStatistics();
refreshWaterHistory();
refreshForecast();


if (dashboardPreferences().liveRefresh === "disabled") {
    setInterval(() => {
        connection("warning", "Automatic live refresh paused");
    }, 1000);
}

setInterval(updateClock, 1000);
automaticRefresh(refreshLive, 2000);
automaticRefresh(refreshStatistics, 10000);
setInterval(refreshWaterHistory, 300000);
setInterval(refreshForecast, 900000);
setInterval(refreshWaterThresholds, 60000);
