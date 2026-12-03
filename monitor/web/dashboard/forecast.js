"use strict";

const precipitationForecast = (() => {

    const horizons = {
        "24h": 24,
        "48h": 48,
        "72h": 72,
        "7d": 168
    };

    const defaults = {
        overview: "72h",
        detail: "7d"
    };

    const groupHours = {
        "24h": 6,
        "48h": 12,
        "72h": 12,
        "7d": 24
    };

    let cached = null;
    let fetchedAt = 0;
    let pending = null;

    function validAmount(value) {
        return Number.isFinite(value) && value >= 0;
    }

    function preference(scope, field, fallback) {
        try {
            return localStorage.getItem(
                `sumppi.forecast.${scope}.${field}`
            ) ?? fallback;
        } catch {
            return fallback;
        }
    }

    function remember(scope, field, value) {
        try {
            localStorage.setItem(
                `sumppi.forecast.${scope}.${field}`,
                value
            );
        } catch {
            // Browser storage may be unavailable.
        }
    }

    function element(tag, className, text) {
        const node = document.createElement(tag);

        if (className) node.className = className;

        if (text !== undefined) {
            node.textContent = text;
        }

        return node;
    }

    function timeLabel(epoch, compact = false) {
        return new Date(epoch * 1000)
            .toLocaleString("en-US", {
                timeZone: LOCAL_ZONE,
                weekday: "short",
                ...(compact ? {} : {
                    month: "short",
                    day: "numeric"
                }),
                hour: "numeric",
                ...(compact ? {} : {
                    minute: "2-digit"
                })
            });
    }

    function aggregate(points, now, horizon) {

        const target = now + horizons[horizon] * 3600;

        const desiredDuration =
            groupHours[horizon] * 3600;

        const selected = points
            .filter(p =>
                Number.isFinite(p.start_epoch)
                && Number.isFinite(p.end_epoch)
                && p.end_epoch > p.start_epoch
                && p.end_epoch > now
                && p.start_epoch < target
            )
            .sort((a, b) =>
                a.start_epoch - b.start_epoch
            );

        const groups = [];
        let current = null;
        let cursor = null;

        function finish() {
            if (!current) return;

            current.precipitationType =
                precipitationStyle.combined(
                    current.types
                );

            groups.push(current);
            current = null;
        }

        for (const point of selected) {

            const start = point.start_epoch;
            const end = point.end_epoch;

            if (cursor !== null && start < cursor) {
                throw new Error(
                    "Overlapping forecast intervals"
                );
            }

            if (cursor !== null && start > cursor) {
                finish();

                groups.push({
                    start: cursor,
                    end: start,
                    amount: 0,
                    known: false
                });
            }

            if (current &&
                end - current.start > desiredDuration) {
                finish();
            }

            if (!current) {
                current = {
                    start,
                    end,
                    amount: 0,
                    known: true,
                    types: new Set()
                };
            }

            current.end = end;

            if (validAmount(
                point.precipitation_inches
            )) {
                current.amount +=
                    point.precipitation_inches;

                if (point.precipitation_inches > 0) {
                    current.types.add(
                        point.precipitation_type
                        ?? "unknown"
                    );
                }
            } else {
                current.known = false;
            }

            cursor = end;
        }

        finish();

        if (groups.length &&
            groups[0].start > now) {
            groups.unshift({
                start: now,
                end: groups[0].start,
                amount: 0,
                known: false
            });
        }

        if (cursor !== null && cursor < target) {
            groups.push({
                start: cursor,
                end: target,
                amount: 0,
                known: false
            });
        }

        return groups;
    }

    function drawChart(container, groups, cumulative) {

        const W = 720;
        const H = 220;
        const L = 46;
        const R = 20;
        const T = 18;
        const B = 48;

        const start = groups[0].start;
        const end = groups[groups.length - 1].end;

        let running = 0;
        let complete = true;

        const plotted = groups.map(group => {

            if (!group.known) complete = false;

            running += group.amount;

            return {
                ...group,
                value: cumulative
                    ? complete ? running : null
                    : group.known ? group.amount : null
            };
        });

        const maximum = Math.max(
            0.1,
            ...plotted.map(p => p.value ?? 0)
        );

        const ceiling =
            Math.ceil(maximum * 4) / 4;

        const x = epoch =>
            L + (epoch - start) / (end - start)
                * (W - L - R);

        const y = value =>
            H - B - value / ceiling
                * (H - T - B);

        const svg = svgElement("svg", {
            viewBox: `0 0 ${W} ${H}`,
            role: "img",
            "aria-label": cumulative
                ? "Cumulative forecast precipitation"
                : "Forecast precipitation by period"
        });

        const uncertainId = container.id + "-uncertain-type";
        const pattern = svgElement("pattern", {
            id: uncertainId, width: 8, height: 8,
            patternUnits: "userSpaceOnUse", patternTransform: "rotate(45)"
        });
        pattern.append(
            svgElement("rect", {width: 8, height: 8,
                fill: precipitationStyle.uncertain.base}),
            svgElement("rect", {width: 3, height: 8,
                fill: precipitationStyle.uncertain.stripe})
        );
        const defs = svgElement("defs", {});
        defs.append(pattern);
        svg.append(defs);

        for (let i = 0; i <= 4; i++) {

            const value = ceiling * i / 4;

            svg.append(svgElement("line", {
                x1: L,
                x2: W - R,
                y1: y(value),
                y2: y(value),
                stroke: "#25354b"
            }));

            svg.append(svgElement("text", {
                x: L - 8,
                y: y(value) + 4,
                fill: "#91a4bb",
                "font-size": 11,
                "text-anchor": "end"
            }, `${number(value, 2)}"`));
        }

        const tooltip = element(
            "div",
            "forecast-tooltip muted",
            "Hover over the graph for interval details."
        );

        let path = `M${L} ${y(0)} `;

        for (const point of plotted) {

            const left = x(point.start);
            const right = x(point.end);

            const width = Math.max(1, right - left);

            const description =
                `${timeLabel(point.start)} – `
                + `${timeLabel(point.end)}: `
                + (point.value === null
                    ? "Incomplete forecast"
                    : `${number(point.value, 2)} in`
                        + " liquid equivalent")
                + (cumulative ? "" : " · "
                    + precipitationStyle.label(
                        point.precipitationType
                    ));

            if (point.value === null) {

                svg.append(svgElement("rect", {
                    x: left,
                    y: T,
                    width,
                    height: H - T - B,
                    fill: "#94a3b8",
                    opacity: .12
                }));

                svg.append(svgElement("text", {
                    x: (left + right) / 2,
                    y: T + 14,
                    fill: "#94a3b8",
                    "font-size": 12,
                    "text-anchor": "middle"
                }, "?"));

            } else if (cumulative) {

                // Step at the interval's completion.
                // No assumption about intra-period rainfall.
                path += `H${right} V${y(point.value)} `;

            } else {

                const bar = svgElement("rect", {
                    x: left + width * .12,
                    y: y(point.value),
                    width: width * .76,
                    height: y(0) - y(point.value),
                    fill: point.precipitationType === "unknown"
                        ? `url(#${uncertainId})`
                        : precipitationStyle.color(point.precipitationType),
                    rx: 3
                });

                svg.append(bar);

                if (point.value === 0) {
                    svg.append(svgElement("line", {
                        x1: left + width * .12,
                        x2: right - width * .12,
                        y1: y(0),
                        y2: y(0),
                        stroke: "#60a5fa",
                        "stroke-width": 2
                    }));
                }

                if (point.value > 0 && width > 35) {
                    svg.append(svgElement("text", {
                        x: (left + right) / 2,
                        y: y(point.value) - 5,
                        fill: "#dbeafe",
                        "font-size": 11,
                        "text-anchor": "middle"
                    }, `${number(point.value, 2)}"`));
                }
            }

            const hit = svgElement("rect", {
                x: left,
                y: T,
                width,
                height: H - T - B,
                fill: "transparent",
                tabindex: 0,
                "aria-label": description
            });

            hit.append(svgElement(
                "title", {}, description
            ));

            for (const event of [
                "pointerenter", "pointerdown", "focus"
            ]) {
                hit.addEventListener(event, () => {
                    tooltip.textContent = description;
                });
            }

            svg.append(hit);
        }

        if (cumulative) {
            svg.append(svgElement("path", {
                d: path,
                fill: "none",
                stroke: "#60a5fa",
                "stroke-width": 2.5,
                "pointer-events": "none"
            }));
        }

        for (let i = 0; i <= 4; i++) {

            const epoch =
                start + (end - start) * i / 4;

            svg.append(svgElement("text", {
                x: x(epoch),
                y: H - 22,
                fill: "#91a4bb",
                "font-size": 11,
                "text-anchor": i === 0
                    ? "start"
                    : i === 4 ? "end" : "middle"
            }, timeLabel(epoch, true)));
        }

        container.append(svg, tooltip);
    }

    function controls(container, options, selected, change) {

        const row = element(
            "div", "forecast-controls"
        );

        for (const [value, label] of options) {

            const button = element(
                "button",
                value === selected ? "selected" : "",
                label
            );

            button.type = "button";

            button.setAttribute(
                "aria-pressed",
                String(value === selected)
            );

            button.addEventListener("click", () => {
                change(value);
            });

            row.append(button);
        }

        container.append(row);
    }

    function metric(container, label, value) {

        const item = element("div", "forecast-metric");

        item.append(
            element("div", "muted", label),
            element("strong", "", value)
        );

        container.append(item);
    }

    function render(scope, result) {

        const container = $(
            scope === "overview"
                ? "forecast-days"
                : "analysis-forecast"
        );

        const statusId = scope === "overview"
            ? "forecast-status"
            : "analysis-forecast-status";

        container.classList.add("forecast-graph");
        container.replaceChildren();

        let horizon = preference(
            scope, "horizon", defaults[scope]
        );

        if (!Object.hasOwn(horizons, horizon)) {
            horizon = defaults[scope];
        }

        const cumulative = scope === "detail"
            && preference(scope, "mode", "period")
                === "cumulative";

        controls(
            container,
            [
                ["24h", "24h"],
                ["48h", "48h"],
                ["72h", "72h"],
                ["7d", "7 days"]
            ],
            horizon,
            value => {
                remember(scope, "horizon", value);
                render(scope, result);
            }
        );

        if (scope === "detail") {
            controls(
                container,
                [
                    ["period", "Per period"],
                    ["cumulative", "Cumulative"]
                ],
                cumulative ? "cumulative" : "period",
                value => {
                    remember(scope, "mode", value);
                    render(scope, result);
                }
            );
        }

        if (result.status !== "ok") {

            setText(statusId,
                `Forecast ${result.status ?? "unavailable"}`
            );

            return;
        }

        const groups = aggregate(
            result.points ?? [],
            Date.now() / 1000,
            horizon
        );

        if (!groups.length) {
            setText(statusId, "No forecast coverage");
            return;
        }

        const known = groups.filter(p => p.known);

        const complete =
            known.length === groups.length;

        const total = known.reduce(
            (sum, p) => sum + p.amount, 0
        );

        const peak = known.reduce(
            (best, p) =>
                !best || p.amount > best.amount
                    ? p : best,
            null
        );

        const metrics = element(
            "div", "forecast-metrics"
        );

        metric(
            metrics,
            complete
                ? "Forecast total"
                : "Known complete-period subtotal",
            known.length
                ? `${number(total, 2)} in`
                : "--"
        );

        metric(
            metrics,
            "Peak displayed period",
            peak && peak.amount > 0
                ? `${number(peak.amount, 2)} in`
                : peak ? "No known precipitation" : "--"
        );

        container.append(metrics);

        if (peak && peak.amount > 0) {
            container.append(element(
                "div", "muted forecast-peak",
                `${timeLabel(peak.start)} – `
                + `${timeLabel(peak.end)}`
            ));
        }

        const series =
            result.native_forecast_series ?? {};

        for (const [key, label] of [
            ["snowfallAmount", "Expected snowfall"],
            ["iceAccumulation", "Expected ice"]
        ]) {
            if (scope === "detail" && key === "snowfallAmount") continue;

            const accumulation =
                precipitationStyle.accumulation(
                    series[key],
                    groups[0].start,
                    groups[groups.length - 1].end
                );

            if (accumulation.total > 0
                || scope === "detail") {

                metric(
                    metrics,
                    accumulation.complete
                        ? label
                        : label + " (known subtotal)",
                    accumulation.total === null
                        ? "--"
                        : `${number(
                            accumulation.total, 2
                        )} in`
                );
            }
        }

        drawChart(container, groups, cumulative);

        if (!cumulative) {
            precipitationStyle.legend(container);
        }

        container.append(element(
            "div", "muted",
            "Precipitation bars show liquid equivalent. "
            + "Snow and ice depths are separate "
            + "whole-native-interval totals."
        ));

        const coverage =
            `${timeLabel(groups[0].start)} – `
            + `${timeLabel(
                groups[groups.length - 1].end
            )}`;

        container.append(element(
            "div", "muted forecast-coverage",
            `Displayed coverage: ${coverage} (Eastern)`
        ));

        if (scope === "detail") {

            const exportButton = element(
                "button", "", "Export native forecast CSV"
            );

            exportButton.addEventListener("click", () => {

                const csv = [
                    "start_utc,end_utc,precipitation_inches,precipitation_type",
                    ...(result.points ?? []).map(p => [
                        new Date(p.start_epoch * 1000)
                            .toISOString(),
                        new Date(p.end_epoch * 1000)
                            .toISOString(),
                        p.precipitation_inches ?? "",
                        p.precipitation_type ?? "unknown"
                    ].join(","))
                ].join("\r\n");

                const url = URL.createObjectURL(
                    new Blob([csv], {
                        type: "text/csv;charset=utf-8"
                    })
                );

                const link =
                    document.createElement("a");

                link.href = url;
                link.download =
                    `sumppi-forecast-${Date.now()}.csv`;

                link.click();

                setTimeout(
                    () => URL.revokeObjectURL(url),
                    1000
                );
            });

            container.append(exportButton);
        }

        setText(statusId,
            "NWS liquid-equivalent precipitation · "
            + `Age ${number(result.age_hours, 1)}h · `
            + (complete
                ? "Complete displayed intervals"
                : "Incomplete coverage; ? indicates missing")
            + " · Whole native intervals retained"
        );
    }

    async function getForecast() {

        if (cached &&
            Date.now() - fetchedAt < 300000) {
            return cached;
        }

        if (!pending) {
            pending = api("/weather/forecast")
                .then(result => {
                    cached = result;
                    fetchedAt = Date.now();
                    return result;
                })
                .finally(() => {
                    pending = null;
                });
        }

        return pending;
    }

    async function refresh(scope) {

        try {
            const result = await getForecast();
            render(scope, result);

        } catch (error) {

            const container = $(
                scope === "overview"
                    ? "forecast-days"
                    : "analysis-forecast"
            );

            container.replaceChildren();

            setText(
                scope === "overview"
                    ? "forecast-status"
                    : "analysis-forecast-status",
                `Forecast unavailable: ${error.message}`
            );
        }
    }

    return {refresh};

})();
