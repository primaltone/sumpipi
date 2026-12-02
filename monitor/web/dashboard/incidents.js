"use strict";

(() => {
    const labels = {
        water: "Water level",
        sensor: "Distance sensor fault",
        monitoring: "Monitoring unavailable"
    };

    let panel;
    let content;
    let status;
    let filter;
    let counts;
    let lastResult = null;
    let loading = false;
    let lastRefresh = 0;

    function element(tag, text, className) {
        const node = document.createElement(tag);

        if (text !== undefined) {
            node.textContent = text;
        }

        if (className) {
            node.className = className;
        }

        return node;
    }

    function formatDate(value) {
        if (!value) return "—";

        const date = new Date(value);

        if (!Number.isFinite(date.getTime())) {
            return "Unavailable";
        }

        return date.toLocaleString("en-US", {
            timeZone: LOCAL_ZONE
        });
    }

    function duration(start, end) {
        const a = Date.parse(start);
        const b = end ? Date.parse(end) : Date.now();

        if (!Number.isFinite(a) ||
            !Number.isFinite(b) || b < a) {
            return "Unavailable";
        }

        const seconds = Math.floor((b - a) / 1000);
        const days = Math.floor(seconds / 86400);
        const hours = Math.floor(seconds / 3600) % 24;
        const minutes = Math.floor(seconds / 60) % 60;

        return [
            days ? `${days}d` : "",
            hours ? `${hours}h` : "",
            minutes ? `${minutes}m` : "",
            `${seconds % 60}s`
        ].filter(Boolean).join(" ");
    }

    function field(parent, label, value) {
        const item = element("div", undefined,
            "incident-field");

        item.append(
            element("span", label),
            element("strong", String(value ?? "—"))
        );

        parent.append(item);
    }

    function render() {
        if (!lastResult) return;

        const result = lastResult;

        counts.replaceChildren();
        content.replaceChildren();

        if (result.status !== "ok") {
            status.textContent =
                result.status === "not_initialized"
                ? "Incident tracking is not yet initialized."
                : "Incident history unavailable.";

            for (const label of [
                "Active", "Unacknowledged", "Recovered"
            ]) {
                field(counts, label, "—");
            }

            return;
        }

        field(counts, "Active", result.counts.active);
        field(counts, "Unacknowledged",
            result.counts.unacknowledged);
        field(counts, "Recovered", result.counts.recovered);

        status.textContent =
            `Showing up to ${result.limit} recent incidents.`;

        const rows = result.incidents.filter(row => {
            if (filter.value === "active") {
                return !row.recovered_at;
            }

            if (filter.value === "recovered") {
                return Boolean(row.recovered_at);
            }

            return true;
        });

        if (!rows.length) {
            content.append(element(
                "p", "No matching incidents."
            ));
            return;
        }

        for (const row of rows) {
            const item = element(
                "article", undefined, "incident-entry"
            );

            const recovered = Boolean(row.recovered_at);

            item.dataset.severity = recovered
                ? "recovered" : row.current_severity;

            const heading = element(
                "div", undefined, "incident-heading"
            );

            heading.append(
                element("strong",
                    labels[row.category] || row.category),
                element("span",
                    recovered ? "Recovered"
                    : row.acknowledged_at
                    ? "Active · acknowledged"
                    : "Active · unacknowledged",
                    "incident-state")
            );

            item.append(heading);

            const details = element(
                "div", undefined, "incident-grid"
            );

            field(details, "Incident ID", row.id);

            field(details, "Highest severity",
                row.highest_severity);

            field(details, "Detected",
                formatDate(row.started_at));

            field(details, "Duration",
                duration(row.started_at, row.recovered_at));

            if (row.category === "water") {
                field(details, "Peak water level",
                    Number.isFinite(row.peak_water_height_in)
                    ? `${row.peak_water_height_in.toFixed(2)} in`
                    : "Unavailable");
            }

            field(details, "Notification events",
                row.event_count);

            field(details, "Acknowledged",
                formatDate(row.acknowledged_at));

            field(details, "Recovered",
                formatDate(row.recovered_at));

            item.append(details);

            if (row.origin === "restored") {
                item.append(element(
                    "p",
                    "Restored incident: original start time unknown."
                ));
            }

            window.SumpPiOwner?.attach(item, row);

            content.append(item);
        }
    }

    async function refresh(force = false) {
        if (loading || !panel) return;

        if (!force) {
            if (location.hash !== "#events") return;
            if (!panel.getClientRects().length) return;

            if (Date.now() - lastRefresh < 15000) {
                return;
            }
        }

        loading = true;
        lastRefresh = Date.now();

        try {
            const result = await api(
                "/alarms/incidents", {limit: 100}
            );

            if (result.status === "ok" || !lastResult) {
                lastResult = result;
                render();
            } else {
                status.textContent =
                    "Incident refresh unavailable; "
                    + "previous results retained.";
            }
        } catch (error) {
            status.textContent =
                "Incident refresh failed; "
                + "displayed information may be stale.";
        } finally {
            loading = false;
        }
    }

    function initialize() {
        const anchor = document.getElementById(
            "alarm-events-content"
        );

        if (!anchor) {
            console.error("Incident dashboard anchor missing");
            return;
        }

        panel = element(
            "section", undefined, "incident-panel"
        );

        panel.id = "incident-history-panel";

        panel.append(element("h3", "Alarm incidents"));

        counts = element(
            "div", undefined, "incident-grid incident-counts"
        );

        panel.append(counts);

        for (const label of [
            "Active", "Unacknowledged", "Recovered"
        ]) {
            field(counts, label, "—");
        }

        const controls = element(
            "div", undefined, "alarm-history-controls"
        );

        filter = element("select");
        filter.setAttribute("aria-label", "Incident filter");

        for (const [value, label] of [
            ["all", "All incidents"],
            ["active", "Active incidents"],
            ["recovered", "Recovered incidents"]
        ]) {
            const option = element("option", label);
            option.value = value;
            filter.append(option);
        }

        filter.addEventListener("change", render);

        const button = element("button", "Refresh incidents");
        button.type = "button";
        button.addEventListener("click", () => refresh(true));

        controls.append(filter, button);
        panel.append(controls);

        status = element("p", "Waiting for incident data.");
        status.setAttribute("role", "status");

        content = element("div");

        panel.append(status, content);
        anchor.prepend(panel);

        window.SumpPiOwner?.initialize();

        window.addEventListener(
            "sumppi-owner-changed", render
        );

        refresh();

        window.addEventListener("hashchange", () => {
            if (location.hash === "#events") {
                refresh(true);
            }
        });

        setInterval(refresh, 5000);
    }

    if (document.readyState === "loading") {
        document.addEventListener(
            "DOMContentLoaded", initialize, {once: true}
        );
    } else {
        initialize();
    }
})();
