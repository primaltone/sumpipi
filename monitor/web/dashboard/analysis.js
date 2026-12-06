"use strict";

(() => {

    const pages = {
        water: {
            description:
                "Historical sump water measurements and thresholds",
            endpoint: "/water",
            title: "WATER LEVEL HISTORY"
        },
        pump: {
            description:
                "Reconstructed pump cycles and operating time",
            endpoint: "/pump/activity",
            title: "PUMP ACTIVITY"
        },
        environment: {
            description:
                "Historical basement temperature and humidity",
            endpoint: "/environment",
            title: "BASEMENT ENVIRONMENT"
        },
        weather: {
            description:
                "NOAA observations and National Weather Service forecasts",
            endpoint: "/weather/history",
            title: "HISTORICAL WEATHER"
        }
    };

    const presets = {
        "1h": 3600,
        "6h": 21600,
        "24h": 86400,
        "7d": 604800,
        "30d": 2592000,
        "1y": 31536000
    };

    let activePage = null;
    let lastResult = null;
    let renderedPage = null;
    let requestGeneration = 0;

    const pageRanges = {};
    let selectedPreset = "7d";
    let rangeMode = "rolling";

    function latestEnd() {
        return Math.floor(Date.now() / 60000) * 60;
    }

    function updateNavigation() {
        const start = inputEpoch("analysis-start");
        const end = inputEpoch("analysis-end");
        const duration = end - start;

        const enabled =
            selectedPreset !== "all"
            && finite(duration)
            && duration > 0;

        $("analysis-previous").disabled = !enabled;

        $("analysis-next").disabled =
            !enabled || end >= latestEnd();

        $("analysis-latest").disabled =
            !enabled || end >= latestEnd();

        for (const button of document.querySelectorAll(
            "[data-range]"
        )) {
            button.classList.toggle(
                "selected",
                button.dataset.range === selectedPreset
            );
        }

        setText(
            "analysis-range-mode",
            selectedPreset === "custom"
                ? "Custom range"
                : selectedPreset === "all"
                    ? "All history"
                    : rangeMode === "historical"
                        ? `Historical range: ${selectedPreset}`
                        : `Past ${selectedPreset}`
        );
    }

    function localInput(epoch) {
        const date = new Date(epoch * 1000);

        const shifted = new Date(
            date.getTime()
            - date.getTimezoneOffset() * 60000
        );

        return shifted.toISOString().slice(0, 16);
    }

    function inputEpoch(id) {
        return Math.floor(
            new Date($(id).value).getTime() / 1000
        );
    }

    function iso(epoch) {
        return new Date(epoch * 1000)
            .toISOString().replace(".000", "");
    }

    function dateLabel(epoch) {
        return new Date(epoch * 1000)
            .toLocaleString("en-US", {
                timeZone: LOCAL_ZONE,
                month: "short",
                day: "numeric",
                year: "numeric",
                hour: "numeric",
                minute: "2-digit"
            });
    }

    function stationDate(epoch) {
        const parts = new Intl.DateTimeFormat(
            "en-US", {
                timeZone: LOCAL_ZONE,
                year: "numeric",
                month: "2-digit",
                day: "2-digit"
            }
        ).formatToParts(new Date(epoch * 1000));

        const values = Object.fromEntries(
            parts.map(p => [p.type, p.value])
        );

        return `${values.year}-${values.month}-${values.day}`;
    }

    function setRange(start, end) {
        $("analysis-start").value = localInput(start);
        $("analysis-end").value = localInput(end);
    }

    function selectPreset(name) {
        selectedPreset = name;
        rangeMode = "rolling";
        const end = latestEnd();

        if (name === "all") {
            updateNavigation();
            return;
        }

        const start = end - presets[name];

        setRange(start, end);
        updateNavigation();
    }

    function summaryCard(label, value) {
        const card = document.createElement("div");
        card.className = "panel";

        const caption = document.createElement("div");
        caption.className = "muted";
        caption.textContent = label;

        const metric = document.createElement("strong");
        const unavailable = value == null
            || (typeof value === "number" && !Number.isFinite(value))
            || (typeof value === "string"
                && /^(--|NaN|undefined|null)(\s|$)/.test(value));

        metric.textContent = unavailable ? "No data" : value;

        if (unavailable) {
            metric.classList.add("muted");
        }

        card.append(caption, metric);

        $("analysis-summary").append(card);
    }

    function finite(value) {
        return typeof value === "number"
            && Number.isFinite(value);
    }

    function extrema(values, mode) {
        const selected = values.filter(finite);

        if (!selected.length) return null;

        return mode === "min"
            ? Math.min(...selected)
            : Math.max(...selected);
    }

    function sum(values) {
        return values.filter(finite)
            .reduce((total, value) => total + value, 0);
    }

    const measurementRangeState = new Map();

    function plot(title, unit, points, options = {},
                  previousWrapper = null) {
        const wrapper = document.createElement("div");
        wrapper.className = "analysis-plot";

        const heading = document.createElement("h4");
        heading.textContent = title;

        const tooltip = document.createElement("div");
        tooltip.className = "chart-tooltip";
        tooltip.textContent = "Hover over a measurement for details";

        wrapper.append(heading);

        const supportsRange = points.some(p =>
            finite(p.min) && finite(p.max)
            && p.min !== p.max
        );

        const showRange = supportsRange
            && measurementRangeState.get(title) === true;

        const mount = () => {
            if (previousWrapper) {
                previousWrapper.replaceWith(wrapper);
            } else {
                $("analysis-charts").append(wrapper);
            }
        };

        if (supportsRange) {
            wrapper.append(measurementRangeControl(
                showRange,
                checked => {
                    measurementRangeState.set(title, checked);
                    plot(title, unit, points, options, wrapper);
                }
            ));
        }

        const series = options.series ?? [{
            field: "value",
            color: options.color ?? "#4db6ed"
        }];

        const values = points.filter(p => finite(p.x)).flatMap(p =>
            (showRange
                ? [p.value, p.min, p.max]
                : series.map(item => p[item.field])).filter(finite)
        );

        if (!values.length) {
            const message = document.createElement("p");
            message.className = "muted";
            message.textContent =
                "No observations available for this range.";

            wrapper.append(message);
            mount();
            return;
        }

        const W = 1000;
        const H = 290;
        const L = 62;
        const R = 22;
        const T = 20;
        const B = 42;

        const xMin = options.start
            ?? Math.min(...points.map(p => p.x));

        const xMax = Math.max(
            xMin + 1,
            options.end
            ?? Math.max(...points.map(p => p.x))
        );

        for (const threshold of options.thresholds ?? []) {
            if (finite(threshold.value)) {
                values.push(threshold.value);
            }
        }

        const yMin = Math.min(
            options.minimum ?? Infinity,
            ...values
        );

        const yMax = Math.max(
            yMin + 0.1,
            options.maximum ?? -Infinity,
            ...values
        );

        const x = value =>
            L + (value - xMin) / (xMax - xMin)
            * (W - L - R);

        const y = value =>
            H - B - (value - yMin) / (yMax - yMin)
            * (H - T - B);

        const svg = svgElement("svg", {
            viewBox: `0 0 ${W} ${H}`,
            role: "img",
            "aria-label": title
        });

        for (let i = 0; i <= 4; i++) {
            const level = yMin + (yMax - yMin) * i / 4;

            svg.append(svgElement("line", {
                x1: L, x2: W - R,
                y1: y(level), y2: y(level),
                stroke: "#25354b"
            }));

            svg.append(svgElement("text", {
                x: L - 9,
                y: y(level) + 4,
                fill: "#91a4bb",
                "font-size": 11,
                "text-anchor": "end"
            }, `${number(level, 1)} ${unit}`));
        }

        for (const threshold of options.thresholds ?? []) {
            svg.append(svgElement("line", {
                x1: L, x2: W - R,
                y1: y(threshold.value),
                y2: y(threshold.value),
                stroke: threshold.color,
                "stroke-dasharray": "6 4"
            }));
        }

        if (options.series) {
            const legend = document.createElement("div");
            legend.className = "precipitation-legend";

            for (const item of series) {
                const label = document.createElement("span");
                const swatch = document.createElement("i");
                swatch.style.backgroundColor = item.color;
                label.append(swatch, item.label);
                legend.append(label);
            }

            wrapper.append(legend);
        }

        const width = Math.max(1, Math.min(
            35,
            (W - L - R) / points.length * .75
        )) / series.length;

        for (const [index, item] of series.entries()) {
            let line = "";
            let previous = false;

            for (const [pointIndex, p] of points.entries()) {
                const value = p[item.field];

                if (!finite(value) || !finite(p.x)) {
                    previous = false;
                    continue;
                }

                const px = x(p.x);

                if (showRange && finite(p.min) && finite(p.max)) {
                    svg.append(svgElement("line", {
                        x1: px, x2: px,
                        y1: y(p.min), y2: y(p.max),
                        stroke: item.color,
                        "stroke-opacity": .35
                    }));
                }

                if (options.bars) {
                    svg.append(svgElement("rect", {
                        x: px + (index - series.length / 2) * width,
                        y: y(value),
                        width,
                        height: Math.max(1, y(yMin) - y(value)),
                        fill: item.color,
                        opacity: .85
                    }));
                } else {
                    line += `${previous ? "L" : "M"}${px} ${y(value)} `;

                    if (options.series && !previous
                        && !finite(points[pointIndex + 1]?.[item.field])) {
                        svg.append(svgElement("circle", {
                            cx: px, cy: y(value), r: 2.5, fill: item.color
                        }));
                    }

                    previous = true;
                }
            }

            if (!options.bars) {
                svg.append(svgElement("path", {
                    d: line,
                    fill: "none",
                    stroke: item.color,
                    "stroke-width": 1.7
                }));
            }
        }

        for (let i = 0; i <= 5; i++) {
            const epoch =
                xMin + (xMax - xMin) * i / 5;

            svg.append(svgElement("text", {
                x: x(epoch),
                y: H - 12,
                fill: "#91a4bb",
                "font-size": 11,
                "text-anchor": "middle"
            }, graphDateLabel(
                epoch, xMax - xMin, options.dateOnly
            )));
        }

        const cursor = svgElement("line", {
            x1: L, x2: L,
            y1: T, y2: H - B,
            stroke: "#91a4bb",
            "stroke-dasharray": "3 3",
            visibility: "hidden"
        });

        svg.append(cursor);

        svg.addEventListener("pointermove", event => {
            const matrix = svg.getScreenCTM();

            if (!matrix) return;

            const position = new DOMPoint(
                event.clientX,
                event.clientY
            ).matrixTransform(matrix.inverse());

            const epoch = xMin
                + (position.x - L) / (W - L - R)
                * (xMax - xMin);

            const nearest = points.reduce(
                (best, p) =>
                    Math.abs(p.x - epoch)
                    < Math.abs(best.x - epoch)
                    ? p : best,
                points[0]
            );

            const px = x(nearest.x);

            cursor.setAttribute("x1", px);
            cursor.setAttribute("x2", px);
            cursor.setAttribute("visibility", "visible");

            const label = options.dateOnly
                ? new Date(nearest.x * 1000)
                    .toISOString().slice(0, 10)
                : dateLabel(nearest.x);

            if (options.series) {
                const measurements = series.map(item => {
                    const value = nearest[item.field];
                    const text = nearest[item.trace]
                        ? "Trace"
                        : finite(value) ? `${number(value, 2)} ${unit}` : "Missing";
                    return `${item.label}: ${text}`;
                });
                tooltip.textContent = [label, ...measurements].join(" · ");
                return;
            }

            tooltip.textContent =
                `${label} · ${title}: `
                + (finite(nearest.value)
                    ? `${number(nearest.value, 2)} ${unit}`
                    : nearest.coverage === "filtered"
                        ? "Filtered by quality policy"
                        : nearest.coverage === "unknown"
                            ? "Coverage unknown"
                            : nearest.coverage === "partial"
                                ? "Incomplete coverage"
                                : "Missing")
                + (nearest.trace ? " · Trace precipitation" : "")
                + (nearest.qualityReported === false ? " · No source quality flag" : "")
                + (finite(nearest.value)
                    && nearest.coverage === "partial"
                    ? " · Incomplete coverage"
                    : finite(nearest.value)
                        && nearest.coverage === "unknown"
                        ? " · Coverage unknown"
                        : "")
                + (finite(nearest.min)
                    ? ` · Min ${number(nearest.min, 2)}`
                    : "")
                + (finite(nearest.max)
                    ? ` · Max ${number(nearest.max, 2)}`
                    : "")
                + (nearest.quality
                    ? ` · Quality: ${nearest.quality}`
                    : "")
                + (nearest.reasons?.length
                    ? ` · ${nearest.reasons.join(", ")}`
                    : "");
        });

        svg.addEventListener("pointerleave", () => {
            cursor.setAttribute("visibility", "hidden");
        });

        bindChartRangeSelection(svg, {
            left: L, right: W - R, top: T, bottom: H - B
        }, (from, to) => {
            const span = xMax - xMin;
            let start = xMin + from * span;
            let end = xMin + to * span;

            if (options.dateOnly) {
                // Daily weather uses UTC coordinates for station calendar dates.
                const day = 86400;
                start = Math.floor(start / day) * day + day / 2;
                end = Math.ceil(end / day) * day + day / 2;
            } else {
                start = Math.floor(start / 60) * 60;
                end = Math.min(Math.ceil(end / 60) * 60, latestEnd());
            }

            if (end <= start) return;
            selectedPreset = "custom";
            rangeMode = "custom";
            setRange(start, end);
            loadAnalysis();
        }, () => {
            selectPreset("7d");
            loadAnalysis();
        });

        wrapper.append(svg, tooltip);
        mount();
    }

    function pointEpoch(point) {
        return point.timestamp_utc
            ?? point.completion_epoch
            ?? (
                (point.start_epoch + point.end_epoch) / 2
            );
    }

    function renderWaterAnalysis(result) {
        const raw = result.resolution === "raw";

        const points = result.points.map(p => ({
            x: pointEpoch(p),
            value: raw ? p.water_height_in : p.average_in,
            min: raw ? p.water_height_in : p.min_in,
            max: raw ? p.water_height_in : p.max_in,
            count: raw ? 1 : p.selected_count
        }));

        summaryCard("Minimum",
            number(extrema(points.map(p => p.min), "min"), 2)
            + " in");

        summaryCard("Maximum",
            number(extrema(points.map(p => p.max), "max"), 2)
            + " in");

        plot("Water level", "in", points, {
            start: result.start_epoch,
            end: result.end_epoch,
            minimum: 0,
            maximum: 21,
            thresholds: waterThresholds()
        });
    }

    function renderPumpAnalysis(result) {
        const points = result.points;

        const recorded = points.filter(p =>
            p.activity_records > 0
            || (finite(p.cycle_count) && p.cycle_count > 0)
            || (finite(p.runtime_ms) && p.runtime_ms > 0)
        );

        const confirmedZero = points.length > 0
            && result.range_coverage?.coverage_status === "complete"
            && points.every(p =>
                p.coverage_status === "complete"
                && p.cycle_count === 0
                && p.runtime_ms === 0
            );

        const known = recorded.length > 0 || confirmedZero;

        summaryCard("Recorded accepted cycles",
            known
                ? number(sum(points.map(p => p.cycle_count)), 0)
                : "No data");

        summaryCard("Recorded operating hours",
            known
                ? number(sum(points.map(p => p.runtime_ms))
                    / 3600000, 2)
                : "No data");

        summaryCard("Estimated recorded discharge",
            known
                ? number(sum(points.map(p => p.estimated_gallons)), 1)
                    + " gal"
                : "No data");

        const coverage = result.range_coverage;
        $("pump-data-details").hidden = result.resolution === "raw";
        if (result.resolution !== "raw") {
            const percentage = finite(coverage?.covered_seconds)
                && coverage.requested_seconds > 0
                ? number(100 * coverage.covered_seconds
                    / coverage.requested_seconds, 1) + "%"
                : "No data";

            setText("pump-coverage-text", "Monitoring coverage: " + percentage);
            $("pump-coverage-note").hidden =
                coverage?.coverage_status === "complete";
        }

        const metric = field => points.map(p => ({
            x: pointEpoch(p),

            // Preserve recorded activity, but show zero
            // only when the entire bucket has coverage.
            value: p.coverage_status === "complete"
                || p.activity_records > 0
                || p.cycle_count > 0
                || p.runtime_ms > 0
                ? p[field] : null,
            coverage: p.coverage_status
        }));

        const options = {
            start: result.start_epoch,
            end: result.end_epoch,
            minimum: 0,
            bars: true
        };

        plot("Pump cycles", "cycles",
            metric("cycle_count"), options);

        plot("Operating time", "s",
            metric("runtime_seconds"), {
                ...options,
                color: "#4dd4a0"
            });

        plot("Estimated discharge", "gal",
            metric("estimated_gallons"), {
                ...options,
                color: "#efb34f"
            });
    }

    function renderEnvironmentAnalysis(result) {
        const raw = result.resolution === "raw";

        for (const [field, label, unit, color] of [
            ["temperature_f", "Temperature", "°F", "#efb34f"],
            ["humidity_pct", "Relative humidity", "%", "#4db6ed"]
        ]) {

            const points = result.points.map(p => ({
                x: pointEpoch(p),
                value: raw ? p[field] : p[field]?.average,
                min: raw ? p[field] : p[field]?.min,
                max: raw ? p[field] : p[field]?.max,
                coverage: p.coverage_status,
                quality: p.measurement_quality,
                reasons: p.quality_reasons,
                count: raw ? 1 : p.selected_count
            }));

            summaryCard(`${label} minimum`,
                number(extrema(points.map(p => p.min), "min"), 1)
                + ` ${unit}`);

            summaryCard(`${label} maximum`,
                number(extrema(points.map(p => p.max), "max"), 1)
                + ` ${unit}`);

            plot(label, unit, points, {
                start: result.start_epoch,
                end: result.end_epoch,
                color
            });
        }
    }

    function renderHourlyWeatherAnalysis(result) {
        const range = {start: result.start_epoch, end: result.end_epoch};
        const midpoint = p => (p.start_epoch + p.end_epoch) / 2;

        plot("Hourly precipitation", "in", result.points.map(p => ({
            x: p.precipitation_end_epoch ?? midpoint(p),
            value: p.precipitation_inches,
            trace: p.precipitation_trace,
            qualityReported: p.precipitation_quality_reported
        })), {...range, minimum: 0, bars: true});

        plot("Outdoor temperature", "°F", result.points.map(p => ({
            x: p.temperature_epoch ?? midpoint(p),
            value: p.temperature_f,
            qualityReported: p.temperature_quality_reported
        })), {...range, color: "#efb34f"});
    }

    function renderWeatherAnalysis(result) {
        if (result.resolution === "1h") {
            return renderHourlyWeatherAnalysis(result);
        }

        const points = result.points.map(p => ({
            ...p,
            x: Date.parse(p.observation_date + "T12:00:00Z") / 1000
        }));

        const weatherRange = {
            start: Date.parse(result.start_date + "T00:00:00Z") / 1000,
            end: Date.parse(result.end_date + "T00:00:00Z") / 1000
        };

        const precipitation = points.filter(
            p => finite(p.precipitation_inches)
        );

        summaryCard("Recorded precipitation",
            precipitation.length
                ? number(sum(precipitation.map(
                    p => p.precipitation_inches
                )), 2) + " in"
                : "--");

        summaryCard("Observed days", result.observed_days);
        summaryCard("Days with precipitation data",
            precipitation.length);

        plot("Daily precipitation and snowfall", "in", points, {
            ...weatherRange,
            dateOnly: true,
            minimum: 0,
            bars: true,
            series: [
                {
                    field: "precipitation_inches",
                    trace: "precipitation_trace",
                    label: "Precipitation (liquid equivalent)",
                    color: "#60a5fa"
                },
                {field: "snowfall_inches", label: "Snowfall", color: "#dbeafe"}
            ]
        });

        plot("Outdoor temperature", "°F", points, {
            ...weatherRange,
            dateOnly: true,
            series: [
                {field: "temperature_min_f", label: "Daily low", color: "#4db6ed"},
                {field: "temperature_max_f", label: "Daily high", color: "#efb34f"}
            ]
        });
    }


async function loadForecast(generation) {
    if (generation !== requestGeneration) return;

    await precipitationForecast.refresh("detail");
}

async function loadAnalysis() {
        if (!pages[activePage]) return;

        const page = activePage;
        const hourlyWeather = page === "weather"
            && $("weather-resolution").value === "1h";
        const generation = ++requestGeneration;

        if (rangeMode === "rolling") {
            selectPreset(selectedPreset);
        }

        if (page === "weather") {
            loadForecast(generation);
        }


        let start = inputEpoch("analysis-start");
        let end = inputEpoch("analysis-end");
        let historyBounds = null;

        const preserveGraph =
            renderedPage === page && lastResult !== null;

        $("analysis-export").disabled = true;

        if (!preserveGraph) {
            $("pump-data-details").hidden = true;
            $("pump-data-details").open = false;
            lastResult = null;
            $("analysis-summary").replaceChildren();
            $("analysis-charts").replaceChildren();
        }

        if (selectedPreset === "all" && hourlyWeather) {
            setText("analysis-status",
                "Select a shorter range for hourly weather, or switch to Daily.");
            return;
        }

        if (selectedPreset === "all") {
            setText("analysis-status",
                "Discovering available history...");

            try {
                historyBounds = await api("/history/bounds", {
                    page
                });

                if (generation !== requestGeneration) return;

                if (historyBounds.status !== "ok") {
                    throw new Error("No historical observations");
                }

                if (page === "weather") {
                    start = Date.parse(
                        historyBounds.start_date + "T12:00:00Z"
                    ) / 1000;

                    end = Date.parse(
                        historyBounds.end_date + "T12:00:00Z"
                    ) / 1000;
                } else {
                    start = historyBounds.start_epoch;
                    end = historyBounds.end_epoch;
                }

                setRange(start, end);

            } catch (error) {
                if (generation !== requestGeneration) return;

                setText("analysis-status",
                    `History bounds unavailable (${error.message}).`
                    + (preserveGraph
                        ? " Showing previous successful result."
                        : ""));

                if (preserveGraph && lastResult) {
                    $("analysis-export").disabled =
                        !lastResult.points.length;
                }

                return;
            }
        }

        if (!finite(start) || !finite(end) || end <= start) {
            setText("analysis-status",
                "Select a valid start and end time.");
            return;
        }

        updateNavigation();

        pageRanges[page] = {
            start,
            end,
            preset: selectedPreset,
            mode: rangeMode,
            resolution: $("analysis-resolution").value,
            quality: $("analysis-quality").value,
            weatherResolution: $("weather-resolution").value
        };

        setText(
            "analysis-status",
            preserveGraph
                ? "Loading requested range; previous result displayed."
                : "Loading observations..."
        );

        let parameters;

        if (page === "weather" && !hourlyWeather) {
            parameters = {
                start: historyBounds?.start_date
                    ?? stationDate(start),
                end: historyBounds?.end_date
                    ?? stationDate(end)
            };

            if (parameters.start === parameters.end) {
                setText("analysis-status",
                    "Daily weather requires a range of at least "
                    + "one station calendar day.");
                return;
            }

        } else {
            parameters = {
                start: iso(start),
                end: iso(end),
                resolution: hourlyWeather ? "1h" : $("analysis-resolution").value,
                max_points: 1000
            };

            if (page === "water" || page === "environment") {
                parameters.quality = $("analysis-quality").value;
            }
        }

        try {
            const result = await api(
                pages[page].endpoint,
                parameters
            );

            if (generation !== requestGeneration) return;

            if (result.status === "unavailable") {
                throw new Error("Historical data unavailable");
            }

            $("analysis-summary").replaceChildren();
            $("analysis-charts").replaceChildren();

            lastResult = result;
            renderedPage = page;

            const renderers = {
                water: renderWaterAnalysis,
                pump: renderPumpAnalysis,
                environment: renderEnvironmentAnalysis,
                weather: renderWeatherAnalysis
            };

            renderers[page](result);

            const count = result.points.length;

            let note = "";

            if (count === 0) {
                note = "No historical data available.";
            } else if (page === "pump" && result.resolution === "raw") {
                note = "Recorded completed cycles only.";
            }

            setText("analysis-status", note);

            $("analysis-export").disabled = count === 0;

        } catch (error) {
            if (generation !== requestGeneration) return;

            let message =
                `Query unavailable (${error.message}). `
                + "Try a shorter time range.";

            if (preserveGraph && lastResult) {
                message +=
                    " Showing previous successful result: "
                    + dateLabel(lastResult.start_epoch)
                    + " to "
                    + dateLabel(lastResult.end_epoch)
                    + ".";

                $("analysis-export").disabled =
                    !lastResult.points.length;
            }

            setText("analysis-status", message);
        }

    }

    function exportCSV() {
        if (!lastResult?.points?.length) return;

        function flatten(object, prefix = "") {
            const output = {};

            for (const [key, value] of Object.entries(object)) {
                const name = prefix ? `${prefix}.${key}` : key;

                if (value !== null
                    && typeof value === "object"
                    && !Array.isArray(value)) {
                    Object.assign(output, flatten(value, name));
                } else {
                    output[name] = value;
                }
            }

            return output;
        }

        const rows = lastResult.points.map(flattenRow =>
            flatten({
                ...flattenRow,
                ...(lastResult.quality_policy_version ? {
                    quality_selection: lastResult.quality,
                    quality_policy_version:
                        lastResult.quality_policy_version
                } : {})
            })
        );

        const columns = [...new Set(
            rows.flatMap(row => Object.keys(row))
        )];

        function escapeCSV(value) {
            let text = value == null ? "" : String(value);

            // Prevent spreadsheet formula interpretation
            // of arbitrary textual fields.
            if (typeof value === "string"
                && /^[=+\-@\t\r]/.test(text)) {
                text = "'" + text;
            }

            return '"' + text.replaceAll('"', '""') + '"';
        }

        const csv = [
            columns.map(escapeCSV).join(","),
            ...rows.map(row =>
                columns.map(key =>
                    escapeCSV(row[key])
                ).join(",")
            )
        ].join("\r\n");

        const url = URL.createObjectURL(
            new Blob([csv], {
                type: "text/csv;charset=utf-8"
            })
        );

        const link = document.createElement("a");

        link.href = url;
        link.download = `sumppi-${activePage}-${Date.now()}.csv`;

        link.click();

        setTimeout(() => URL.revokeObjectURL(url), 1000);
    }

    function adjustRange(action) {
        const saved = pageRanges[activePage];
        const useExact = selectedPreset === "all"
            && saved?.preset === "all";

        const start = useExact
            ? saved.start : inputEpoch("analysis-start");

        const end = useExact
            ? saved.end : inputEpoch("analysis-end");

        const duration = end - start;

        if (!finite(duration) || duration <= 0) return;

        if (action === "previous"
            || action === "next") {

            if (selectedPreset === "all") return;

            const step = duration;

            if (action === "previous") {
                rangeMode = selectedPreset === "custom" ? "custom" : "historical";
                setRange(start - step, start);
            } else {
                if (end >= latestEnd()) return;

                const target = Math.min(
                    end + step, latestEnd()
                );

                rangeMode = selectedPreset === "custom" ? "custom"
                    : target >= latestEnd() ? "rolling" : "historical";
                setRange(target - step, target);
            }
        }

        if (action === "in") {
            if (duration <= 120) return;

            selectedPreset = "custom";
            rangeMode = "custom";

            setRange(
                start + duration / 4,
                end - duration / 4
            );
        }

        if (action === "out") {
            selectedPreset = "custom";
            rangeMode = "custom";

            const target = Math.min(end + duration / 2, latestEnd());
            setRange(target - duration * 2, target);
        }

        loadAnalysis();
    }

    function openPage() {
        const page = dashboardPage();

        activePage = page;
        requestGeneration++;

        const supported = Object.hasOwn(pages, page);

        $("analysis-content").hidden = !supported;
        $("analysis-placeholder").hidden = supported;

        if (!supported) return;

        setText("detail-description", pages[page].description);
        setText("analysis-chart-title", pages[page].title);

        $("quality-control").hidden =
            !["water", "environment"].includes(page);

        $("resolution-control").hidden = page === "weather";
        $("weather-resolution-control").hidden = page !== "weather";

        const forecastPanel = $("weather-forecast-panel");
        forecastPanel.hidden = page !== "weather";
        if (location.hash === "#weather-forecast-panel") {
            forecastPanel.scrollIntoView();
            forecastPanel.focus({preventScroll: true});
        }

        const saved = pageRanges[page];

        if (saved) {
            selectedPreset = saved.preset ?? "custom";
            rangeMode = saved.mode ?? "custom";

            if (rangeMode === "rolling"
                && (selectedPreset === "all"
                    || Object.hasOwn(presets, selectedPreset))) {
                selectPreset(selectedPreset);
            } else {
                setRange(saved.start, saved.end);
            }

            $("analysis-resolution").value = saved.resolution;
            $("analysis-quality").value = saved.quality;
            $("weather-resolution").value = saved.weatherResolution ?? "1d";

        } else {
            const preferences = dashboardPreferences();

            selectPreset(
                page === "water"
                    && preferences.waterRange === "30d"
                    || page === "weather"
                    ? "30d"
                    : page === "environment"
                        ? "24h" : "7d"
            );

            $("analysis-resolution").value =
                ["auto", "15m", "1h", "1d"]
                    .includes(preferences.resolution)
                    ? preferences.resolution : "auto";
            $("analysis-quality").value = "valid";
            $("weather-resolution").value = "1d";
        }

        loadAnalysis();
    }

    for (const button of document.querySelectorAll(
        "[data-range]"
    )) {
        button.addEventListener("click", () => {
            selectPreset(button.dataset.range);
            loadAnalysis();
        });
    }

    for (const id of [
        "analysis-start", "analysis-end"
    ]) {
        $(id).addEventListener("input", () => {
            requestGeneration++;
            selectedPreset = "custom";
            rangeMode = "custom";
            updateNavigation();
        });
    }

    $("analysis-latest").addEventListener("click", () => {
        if (selectedPreset === "custom") {
            const duration = inputEpoch("analysis-end") - inputEpoch("analysis-start");
            if (!finite(duration) || duration <= 0) return;
            const end = latestEnd();
            setRange(end - duration, end);
        } else if (Object.hasOwn(presets, selectedPreset)) {
            selectPreset(selectedPreset);
        } else {
            return;
        }
        loadAnalysis();
    });

    $("analysis-apply").addEventListener("click", loadAnalysis);
    $("weather-resolution").addEventListener("change", loadAnalysis);

    $("analysis-export").addEventListener("click", exportCSV);

    for (const [id, action] of [
        ["analysis-previous", "previous"],
        ["analysis-next", "next"],
        ["analysis-zoom-in", "in"],
        ["analysis-zoom-out", "out"]
    ]) {
        $(id).addEventListener("click", () => adjustRange(action));
    }

    window.addEventListener("sumppi-thresholds-changed", () => {
        if (activePage !== "water" || renderedPage !== "water" || !lastResult) return;
        $("analysis-summary").replaceChildren();
        $("analysis-charts").replaceChildren();
        renderWaterAnalysis(lastResult);
    });
    window.addEventListener("hashchange", openPage);

    openPage();

})();
