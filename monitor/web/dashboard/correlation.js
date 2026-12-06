"use strict";

(() => {

    const DAY = 86400;
    const MAX_DAYS = 180;

    let generation = 0;
    let rows = [];
    let selected = null;
    let showWaterMeasurementRange = false;

    const dayFormat = new Intl.DateTimeFormat(
        "en-CA", {
            timeZone: LOCAL_ZONE,
            year: "numeric",
            month: "2-digit",
            day: "2-digit"
        }
    );

    function localDate(epoch) {
        const parts = Object.fromEntries(
            dayFormat.formatToParts(
                new Date(epoch * 1000)
            ).map(p => [p.type, p.value])
        );

        return `${parts.year}-${parts.month}-${parts.day}`;
    }

    function addDays(date, count) {
        const epoch = Date.parse(date + "T00:00:00Z");

        return new Date(
            epoch + count * DAY * 1000
        ).toISOString().slice(0, 10);
    }

    function midnight(date) {

        // Find Eastern midnight without assuming
        // the browser uses Eastern time.
        const guess =
            Date.parse(date + "T00:00:00Z") / 1000;

        for (let hour = 0; hour <= 8; hour++) {
            const epoch = guess + hour * 3600;

            if (localDate(epoch) === date) {
                return epoch;
            }
        }

        throw new Error("Local date conversion failed");
    }

    function iso(epoch) {
        return new Date(epoch * 1000)
            .toISOString().replace(".000", "");
    }

    function preference(key, fallback) {
        try {
            return localStorage.getItem(
                `sumppi.correlation.${key}`
            ) ?? fallback;
        } catch {
            return fallback;
        }
    }

    function remember(key, value) {
        try {
            localStorage.setItem(
                `sumppi.correlation.${key}`, value
            );
        } catch {
            // Storage unavailable.
        }
    }

    function setRange(start, end) {
        $("correlation-start").value = start;
        $("correlation-end").value = end;
    }

    let selectedDays = 30;

    function updateNavigation() {
        const end = $("correlation-end").value;
        const today = localDate(Date.now() / 1000);

        const enabled = Date.parse(end) >
            Date.parse($("correlation-start").value);

        for (const button of document.querySelectorAll(
            "[data-correlation-adjust]"
        )) {
            const action =
                button.dataset.correlationAdjust;

            if (action === "previous") {
                button.disabled = !enabled;
            }

            if (action === "next") {
                button.disabled =
                    !enabled || end >= today;
            }
        }

        $("correlation-latest").disabled =
            !enabled || end >= today;

        for (const button of document.querySelectorAll(
            "[data-correlation-days]"
        )) {
            button.classList.toggle(
                "selected",
                Number(button.dataset.correlationDays)
                    === selectedDays
            );
        }

        setText(
            "correlation-range-mode",
            selectedDays !== null
                ? `Range: ${selectedDays} days`
                : "Custom range"
        );
    }

    function preset(days) {
        selectedDays = days;

        const today = localDate(Date.now() / 1000);
        setRange(addDays(today, -days), today);

        updateNavigation();
    }

    function create(tag, text, className) {
        const node = document.createElement(tag);

        if (text !== undefined) {
            node.textContent = text;
        }

        if (className) node.className = className;

        return node;
    }

    function newRow(date) {
        return {
            date,
            precipitation: null,
            precipitationType: "unknown",
            snowfall: null,
            snowDepth: null,
            temperatureMin: null,
            temperatureMax: null,
            cycles: null,
            runtime: null,
            gallons: null,
            pumpRecords: 0,
            pumpCoveredSeconds: 0,
            pumpCompleteSeconds: 0,
            pumpContinuityBroken: false,
            pumpPreviousEnd: null,
            pumpCoverage: "unknown",
            waterCount: 0,
            waterSum: 0,
            waterMin: null,
            waterMax: null,
            waterAverage: null
        };
    }

    function mergeWater(row, point) {

        const count = point.selected_count;

        if (!Number.isFinite(count)
            || count <= 0
            || !Number.isFinite(point.average_in)) {
            return;
        }

        row.waterCount += count;

        row.waterSum +=
            point.average_in * count;

        row.waterMin = row.waterMin === null
            ? point.min_in
            : Math.min(row.waterMin, point.min_in);

        row.waterMax = row.waterMax === null
            ? point.max_in
            : Math.max(row.waterMax, point.max_in);

        row.waterAverage =
            row.waterSum / row.waterCount;
    }

    function mergePump(row, point) {

        const duration =
            point.end_epoch - point.start_epoch;

        if (Number.isFinite(point.covered_seconds)) {
            row.pumpCoveredSeconds += point.covered_seconds;
        }

        if (row.pumpPreviousEnd !== null
            && (row.pumpPreviousEnd !== point.start_epoch
                || point.coverage_continues_before !== true)) {
            row.pumpContinuityBroken = true;
        }

        if (row.pumpPreviousEnd === null
            && point.start_epoch !== midnight(row.date)) {
            row.pumpContinuityBroken = true;
        }

        row.pumpPreviousEnd = point.end_epoch;

        if (point.coverage_status === "complete") {
            row.pumpCompleteSeconds += duration;
        }

        if (!point.activity_records
            && !(point.cycle_count > 0)
            && !(point.runtime_ms > 0)) return;

        row.pumpRecords += point.activity_records ?? 0;

        row.cycles =
            (row.cycles ?? 0) + point.cycle_count;

        row.runtime =
            (row.runtime ?? 0)
            + point.runtime_seconds / 3600;

        row.gallons =
            (row.gallons ?? 0)
            + point.estimated_gallons;
    }

    function metric(label, value, parent) {

        const item = create(
            "div", undefined, "forecast-metric"
        );

        item.append(
            create("div", label, "muted"),
            create("strong", value)
        );

        parent.append(item);
    }

    function displayDay(index) {

        selected = index;

        const row = rows[index];

        if (!row) return;

        const target = $("correlation-selection");

        target.replaceChildren(
            create("h3", row.date),
            create(
                "p",
                precipitationStyle.label(
                    row.precipitationType
                ),
                "muted"
            )
        );

        const metrics = create(
            "div", undefined, "correlation-metrics"
        );

        const fields = [
            ["Precipitation", row.precipitation, "in", 2],
            ["Snowfall", row.snowfall, "in", 2],
            ["Snow depth", row.snowDepth, "in", 2],
            ["Outdoor minimum", row.temperatureMin, "°F", 1],
            ["Outdoor maximum", row.temperatureMax, "°F", 1],
            ["Pump cycles", row.cycles, "", 0],
            ["Pump runtime", row.runtime, "h", 2],
            ["Estimated discharge", row.gallons, "gal", 0],
            ["Water minimum", row.waterMin, "in", 2],
            ["Water average", row.waterAverage, "in", 2],
            ["Water maximum", row.waterMax, "in", 2]
        ];

        for (const [label, value, unit, digits] of fields) {
            metric(
                label,
                value === null
                    ? "No data"
                    : `${number(value, digits)} ${unit}`,
                metrics
            );
        }

        target.append(metrics);

        target.append(create(
            "p",
            "Water samples: "
                + number(row.waterCount, 0)
                + " · Pump coverage: "
                + row.pumpCoverage + ".",
            "muted"
        ));

        for (const line of document.querySelectorAll(
            ".correlation-cursor"
        )) {
            const left = Number(line.dataset.left);
            const width = Number(line.dataset.width);

            const x =
                left + (index + .5)
                    * width / rows.length;

            line.setAttribute("x1", x);
            line.setAttribute("x2", x);
            line.setAttribute("visibility", "visible");
        }
    }

    function chart(container, title, field, color) {

        const W = 1000;
        const H = 210;
        const L = 72;
        const R = 20;
        const T = 18;
        const B = 36;

        const width = W - L - R;
        const step = width / rows.length;

        const water = field === "waterAverage";
        const temperature = field === "temperatureMax";

        const observed = rows.filter(row =>
            Number.isFinite(row[field])
        );

        const maximum = Math.max(
            water ? 21 : field === "precipitation" ? .1 : 1,
            ...observed.map(row =>
                water && showWaterMeasurementRange
                    ? row.waterMax : row[field]
            )
        );

        const minimum = temperature
            ? Math.min(
                0,
                ...rows.map(row =>
                    row.temperatureMin ?? 0
                )
            )
            : 0;

        const y = value =>
            H - B - (value - minimum)
                / (maximum - minimum)
                * (H - T - B);

        const x = index =>
            L + (index + .5) * step;

        container.append(create("h3", title));

        if (water && observed.some(row =>
            Number.isFinite(row.waterMin)
            && Number.isFinite(row.waterMax)
            && row.waterMin !== row.waterMax
        )) {
            container.append(measurementRangeControl(
                showWaterMeasurementRange,
                checked => {
                    showWaterMeasurementRange = checked;
                    render();
                }
            ));
        }

        const svg = svgElement("svg", {
            viewBox: `0 0 ${W} ${H}`,
            role: "img",
            "aria-label": title
        });

        for (let i = 0; i <= 4; i++) {

            const value = minimum
                + (maximum - minimum) * i / 4;

            svg.append(svgElement("line", {
                x1: L, x2: W - R,
                y1: y(value), y2: y(value),
                stroke: "#25354b"
            }));

            svg.append(svgElement("text", {
                x: L - 8,
                y: y(value) + 4,
                "text-anchor": "end",
                fill: "#91a4bb",
                "font-size": 12
            }, number(
                value,
                field === "cycles" || field === "gallons"
                    ? 0 : 2
            )));
        }

        if (water) {
            for (const {value: level, color: stroke} of waterThresholds()) {
                svg.append(svgElement("line", {
                    x1: L, x2: W - R,
                    y1: y(level), y2: y(level),
                    stroke,
                    "stroke-dasharray": "5 4"
                }));
            }
        }

        let path = "";
        let previous = false;

        for (const [index, row] of rows.entries()) {

            const value = row[field];

            if (!Number.isFinite(value)) {

                svg.append(svgElement("rect", {
                    x: L + index * step,
                    y: T,
                    width: step,
                    height: H - T - B,
                    fill: "#94a3b8",
                    opacity: .09
                }));

                previous = false;

            } else if (water || temperature) {

                if (temperature || (
                    water && showWaterMeasurementRange
                    && Number.isFinite(row.waterMin)
                    && Number.isFinite(row.waterMax)
                )) {
                    svg.append(svgElement("line", {
                        x1: x(index), x2: x(index),
                        y1: y(temperature
                            ? row.temperatureMin ?? value
                            : row.waterMin),
                        y2: y(temperature
                            ? row.temperatureMax
                            : row.waterMax),
                        stroke: color,
                        "stroke-width": 3,
                        opacity: .45
                    }));
                }

                path += `${previous ? "L" : "M"}`
                    + `${x(index)} ${y(value)} `;

                previous = true;

            } else {

                svg.append(svgElement("rect", {
                    x: L + index * step + step * .1,
                    y: y(value),
                    width: step * .8,
                    height: Math.max(1, y(0) - y(value)),
                    fill: field === "precipitation"
                        ? precipitationStyle.color(
                            row.precipitationType
                        )
                        : color,
                    rx: 2
                }));
            }
        }

        if (water || temperature) {
            svg.append(svgElement("path", {
                d: path,
                fill: "none",
                stroke: color,
                "stroke-width": 2
            }));
        }

        const stride = Math.max(
            1, Math.ceil(rows.length / 8)
        );

        for (let i = 0; i < rows.length; i += stride) {

            svg.append(svgElement("text", {
                x: x(i),
                y: H - 12,
                fill: "#91a4bb",
                "font-size": 11,
                "text-anchor": "middle"
            }, rows[i].date.slice(5)));
        }

        const cursor = svgElement("line", {
            x1: L, x2: L,
            y1: T, y2: H - B,
            stroke: "#e2e8f0",
            "stroke-dasharray": "4 3",
            class: "correlation-cursor",
            "data-left": L,
            "data-width": width,
            visibility: "hidden",
            "pointer-events": "none"
        });

        svg.append(cursor);

        for (const [index, row] of rows.entries()) {

            const hit = svgElement("rect", {
                x: L + index * step,
                y: T,
                width: step,
                height: H - T - B,
                fill: "transparent",
                tabindex: 0,
                "aria-label": row.date
            });

            for (const event of [
                "pointerenter", "pointerdown", "focus"
            ]) {
                hit.addEventListener(
                    event, () => displayDay(index)
                );
            }

            svg.append(hit);
        }

        if (rows.length > 1) {
            const firstDate = rows[0].date;
            const dayCount = rows.length;
            bindChartRangeSelection(svg, {
                left: L, right: W - R, top: T, bottom: H - B
            }, (from, to) => {
                const start = Math.floor(from * dayCount);
                const end = Math.ceil(to * dayCount);
                selectedDays = null;
                setRange(addDays(firstDate, start), addDays(firstDate, end));
                load();
            }, () => {
                preset(30);
                load();
            });
        }

        container.append(svg);

        if (!observed.length) {
            container.append(create(
                "p",
                "No confirmed observations for this range.",
                "muted"
            ));
        }
    }

    function render() {

        const container = $("correlation-charts");

        container.replaceChildren();

        if (!rows.length) return;

        chart(
            container,
            "PRECIPITATION (in)",
            "precipitation",
            "#60a5fa"
        );

        precipitationStyle.legend(
            container, true
        );

        const field = $("correlation-metric").value;

        const titles = {
            cycles: "PUMP CYCLES",
            runtime: "PUMP OPERATING HOURS",
            gallons: "ESTIMATED DISCHARGE (gal)"
        };

        chart(
            container,
            titles[field],
            field,
            "#2dd4bf"
        );

        chart(
            container,
            "WATER LEVEL (in)",
            "waterAverage",
            "#60a5fa"
        );

        if ($("correlation-snow").checked) {

            chart(
                container,
                "DAILY SNOWFALL (in)",
                "snowfall",
                "#dbeafe"
            );

            chart(
                container,
                "SNOW DEPTH (in)",
                "snowDepth",
                "#a78bfa"
            );
        }

        if ($("correlation-temperature").checked) {
            chart(
                container,
                "OUTDOOR TEMPERATURE (°F) — MIN/MAX",
                "temperatureMax",
                "#efb34f"
            );
        }

        displayDay(
            Math.min(
                selected ?? rows.length - 1,
                rows.length - 1
            )
        );
    }

    async function load() {

        const token = ++generation;

        rows = [];
        selected = null;

        $("correlation-charts").replaceChildren();
        $("correlation-selection").replaceChildren();

        const start = $("correlation-start").value;
        const end = $("correlation-end").value;

        const days = (
            Date.parse(end) - Date.parse(start)
        ) / 86400000;

        if (!Number.isInteger(days)
            || days < 1 || days > MAX_DAYS) {

            setText(
                "correlation-status",
                "Select a range of 1–180 days."
            );

            return;
        }

        updateNavigation();

        remember("start", start);
        remember("end", end);
        remember("preset", String(selectedDays));

        setText(
            "correlation-status",
            "Loading synchronized observations..."
        );

        const daily = new Map();

        for (let i = 0; i < days; i++) {
            const date = addDays(start, i);
            daily.set(date, newRow(date));
        }

        const parameters = {
            start: iso(midnight(start)),
            end: iso(midnight(end)),
            resolution: "1h",
            max_points: 5000
        };

        const results = await Promise.allSettled([
            api("/weather/history", {start, end}),
            api("/pump/activity", parameters),
            api("/water", {
                ...parameters,
                quality: "valid"
            })
        ]);

        if (token !== generation) return;

        const failures = [];

        const names = [
            "Precipitation", "Pump", "Water"
        ];

        for (const [index, result] of results.entries()) {

            if (result.status !== "fulfilled"
                || result.value.status === "unavailable") {

                failures.push(names[index]);
                continue;
            }

            for (const point of result.value.points ?? []) {

                const date = index === 0
                    ? point.observation_date
                    : localDate(point.start_epoch);

                const row = daily.get(date);

                if (!row) continue;

                if (index === 0) {
                    row.precipitation =
                        point.precipitation_inches ?? null;

                    row.precipitationType =
                        point.precipitation_type ?? "unknown";

                    row.snowfall =
                        point.snowfall_inches ?? null;

                    row.snowDepth =
                        point.snow_depth_inches ?? null;

                    row.temperatureMin =
                        point.temperature_min_f ?? null;

                    row.temperatureMax =
                        point.temperature_max_f ?? null;
                }

                if (index === 1) mergePump(row, point);

                if (index === 2) mergeWater(row, point);
            }
        }

        rows = [...daily.values()];

        for (const row of rows) {
            const duration =
                midnight(addDays(row.date, 1))
                - midnight(row.date);

            row.pumpCoverage =
                row.pumpCompleteSeconds === duration
                    && !row.pumpContinuityBroken
                    && row.pumpPreviousEnd === midnight(addDays(row.date, 1))
                    ? "complete"
                    : row.pumpCoveredSeconds > 0
                        ? "partial" : "unknown";

            if (row.pumpCoverage === "complete"
                && row.cycles === null) {
                row.cycles = 0;
                row.runtime = 0;
                row.gallons = 0;
            }
        }

        render();

        setText(
            "correlation-status",
            `${days} calendar days · Eastern time · `
            + "Shaded intervals indicate unavailable data "
            + "or unconfirmed zero activity."
            + (failures.length
                ? ` Unavailable queries: ${failures.join(", ")}.`
                : "")
        );
    }

    function adjust(action) {

        const start = $("correlation-start").value;
        const end = $("correlation-end").value;

        const days = (
            Date.parse(end) - Date.parse(start)
        ) / 86400000;

        if (!Number.isInteger(days) || days < 1) return;

        if (action === "previous"
            || action === "next") {

            if (action === "previous") {
                setRange(
                    addDays(start, -days),
                    start
                );
            } else {
                const today =
                    localDate(Date.now() / 1000);

                if (end >= today) return;

                const proposed =
                    addDays(end, days);

                const target =
                    proposed > today ? today : proposed;

                setRange(
                    addDays(target, -days),
                    target
                );
            }
        }

        if (action === "in" && days > 1) {
            selectedDays = null;

            const trim = Math.max(
                1, Math.floor(days / 4)
            );

            setRange(
                addDays(start, trim),
                addDays(end, -(days > 2 ? trim : 0))
            );
        }

        if (action === "out") {
            const extra = Math.min(MAX_DAYS - days, days);
            if (extra <= 0) return;

            selectedDays = null;
            const today = localDate(Date.now() / 1000);
            const proposed = addDays(end, Math.ceil(extra / 2));
            const target = proposed > today ? today : proposed;
            setRange(addDays(target, -(days + extra)), target);
        }

        load();
    }

    function exportCSV() {

        if (!rows.length) return;

        const columns = [
            "date", "precipitation",
            "precipitationType", "snowfall", "snowDepth",
            "temperatureMin", "temperatureMax", "cycles",
            "runtime", "gallons", "pumpRecords",
            "pumpCoverage", "pumpCoveredSeconds",
            "waterCount", "waterMin",
            "waterMax", "waterAverage"
        ];

        const csv = [
            columns.join(","),
            ...rows.map(row =>
                columns.map(key =>
                    row[key] ?? ""
                ).join(",")
            )
        ].join("\r\n");

        const url = URL.createObjectURL(
            new Blob([csv], {type: "text/csv"})
        );

        const link = create("a");

        link.href = url;
        link.download = `sumppi-correlation-${Date.now()}.csv`;

        link.click();

        setTimeout(
            () => URL.revokeObjectURL(url), 1000
        );
    }

    function open() {

        const active =
            location.hash === "#correlation";

        $("correlation-content").hidden = !active;

        if (!active) {
            generation++;
            return;
        }

        $("analysis-content").hidden = true;
        $("analysis-placeholder").hidden = true;

        setText(
            "detail-description",
            "Compare precipitation, pump activity "
            + "and water level on a shared timeline."
        );

        load();
    }

    preset(30);

    const savedStart = preference("start", "");
    const savedEnd = preference("end", "");

    if (savedStart && savedEnd) {
        setRange(savedStart, savedEnd);

        const savedPreset =
            Number(preference("preset", "0"));

        selectedDays =
            [7, 30, 90, 180].includes(savedPreset)
            && addDays(savedStart, savedPreset) === savedEnd
                ? savedPreset : null;
    }

    updateNavigation();

    const savedMetric = preference("metric", "cycles");

    if (["cycles", "runtime", "gallons"]
        .includes(savedMetric)) {
        $("correlation-metric").value = savedMetric;
    }

    for (const button of document.querySelectorAll(
        "[data-correlation-days]"
    )) {
        button.addEventListener("click", () => {
            preset(Number(button.dataset.correlationDays));
            load();
        });
    }

    for (const button of document.querySelectorAll(
        "[data-correlation-adjust]"
    )) {
        button.addEventListener("click", () =>
            adjust(button.dataset.correlationAdjust)
        );
    }

    for (const id of [
        "correlation-start", "correlation-end"
    ]) {
        $(id).addEventListener("input", () => {
            selectedDays = null;
            updateNavigation();
        });
    }

    $("correlation-latest")
        .addEventListener("click", () => {
            if (selectedDays === null) {
                const days = (Date.parse($("correlation-end").value)
                    - Date.parse($("correlation-start").value)) / (DAY * 1000);
                if (!Number.isInteger(days) || days < 1) return;
                const today = localDate(Date.now() / 1000);
                setRange(addDays(today, -days), today);
            } else {
                preset(selectedDays);
            }
            load();
        });

    $("correlation-apply")
        .addEventListener("click", load);

    $("correlation-export")
        .addEventListener("click", exportCSV);

    $("correlation-metric")
        .addEventListener("change", event => {

            remember("metric", event.target.value);
            render();
        });

    for (const [id, key] of [
        ["correlation-snow", "snow"],
        ["correlation-temperature", "temperature"]
    ]) {

        const control = $(id);

        control.checked =
            preference(key, "false") === "true";

        control.addEventListener("change", () => {
            remember(key, String(control.checked));
            render();
        });
    }

    window.addEventListener("sumppi-thresholds-changed", () => {
        if (location.hash === "#correlation" && rows.length) render();
    });
    window.addEventListener("hashchange", open);

    open();

})();
