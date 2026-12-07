"use strict";

(() => {

    let busy = false;
    let historyBusy = false;
    let history = [];
    let publicHistory = false;

    function create(tag, text, className) {
        const node = document.createElement(tag);
        if (text !== undefined) node.textContent = text;
        if (className) node.className = className;
        return node;
    }

    function date(value) {
        if (!value) return "--";

        return new Date(value).toLocaleString(
            "en-US", {
                timeZone: LOCAL_ZONE
            }
        );
    }

    function label(value) {
        return String(value ?? "unknown")
            .replaceAll("_", " ");
    }

    function unavailable(message) {

        $("alarm-panel").dataset.severity = "warning";

        setText("alarm-headline", message);
        setText("alarm-heartbeat",
            "Current alarm condition cannot be verified");

        setText("alarm-water", "Unknown");
        setText("alarm-sensor", "Unknown");
        setText("alarm-monitor", "Unavailable");
        setText("alarm-count", "--");
        setText("alarm-pending", "--");
    }

    async function refresh() {

        if (busy) return;
        busy = true;

        try {
            const result = await api("/alarms/status");
            const state = result.state;

            if (result.status !== "ok" || !state) {
                unavailable(
                    result.status === "stale"
                        ? "Alarm service status stale"
                        : "Alarm monitoring unavailable"
                );
                return;
            }

            let severity = "normal";
            let headline = "Water alarm monitoring normal";

            if (state.pump_unusual) {
                severity = "warning";
                headline = "Unusually high pump use";
            }
            if (state.pump_ineffective) {
                severity = "warning";
                headline = "Pump runs without lowering water";
            }

            if (state.environment_offline && severity === "normal") {
                severity = "warning";
                headline = "Temperature and humidity sensor offline";
            }

            if (state.sensor_status !== "ok") {
                severity = "warning";
                headline = "Water measurement unavailable";
            }

            if (state.water_alarm === "high") {
                severity = "warning";
                headline = "HIGH WATER LEVEL";
            }

            if (state.sensor_fault) {
                severity = "critical";
                headline = "WATER SENSOR FAULT";
            }

            if (state.monitoring_unavailable) {
                severity = "critical";
                headline = "WATER MONITORING LOST";
            }

            if (state.water_alarm === "critical") {
                severity = "critical";
                headline = "CRITICAL WATER LEVEL";
            }

            if (result.pending_notifications > 0
                && severity === "normal") {
                severity = "warning";
                headline = "Notifications pending";
            }

            $("alarm-panel").dataset.severity = severity;

            setText("alarm-headline", headline);

            setText("alarm-heartbeat",
                `Service updated ${Math.max(
                    0, Math.floor(result.age_seconds)
                )} seconds ago`
            );

            setText("alarm-water",
                label(state.water_alarm));

            setText("alarm-sensor",
                state.sensor_fault ? "Fault active"
                    : state.sensor_status !== "ok"
                        ? "Unavailable"
                        : Number.isFinite(state.water_height_in)
                            && (
                                state.water_height_in < 0
                                || state.water_height_in >= 32
                            )
                            ? "Suspect reading"
                            : "No confirmed fault"
            );

            setText("alarm-monitor",
                state.monitoring_unavailable
                    ? "Monitoring lost"
                    : label(state.sensor_status)
            );

            setText("alarm-count", result.active_alarms);
            setText("alarm-pending",
                result.pending_notifications);

        } catch {
            unavailable("Alarm status connection lost");

        } finally {
            busy = false;
        }
    }

    async function refreshHistory() {

        if (historyBusy) return;
        historyBusy = true;

        const target = $("alarm-event-list");

        try {
            const filters = {
                limit: $("alarm-history-limit").value,
                include_tests:
                    $("alarm-include-tests").checked
                        ? "1" : "0"
            };
            let result;
            if (!publicHistory) {
                try {
                    result = await api("/alarms/events", filters);
                } catch (error) {
                    if (error.message !== "HTTP 403") throw error;
                    publicHistory = true;
                    $("alarm-history-tests").hidden = true;
                    $("alarm-history-delivery-note").hidden = true;
                }
            }
            if (publicHistory) {
                result = await api("/alarms/public-events", {
                    limit: filters.limit
                });
            }

            target.replaceChildren();

            if (result.status !== "ok") {
                history = [];
                target.append(create(
                    "p", "Alarm history unavailable."
                ));
                return;
            }

            history = result.events;

            if (!history.length) {
                target.append(create(
                    "p",
                    "No recorded alarm events.",
                    "muted"
                ));
                return;
            }

            for (const event of history) {

                const item = create(
                    "article", undefined, "alarm-event"
                );

                item.dataset.priority = event.priority;

                const heading = create(
                    "div", undefined, "alarm-event-heading"
                );

                heading.append(
                    create("strong", publicHistory ? event.label : label(event.event)),
                    create("span", date(event.timestamp))
                );

                if (publicHistory) {
                    item.append(heading);
                    target.append(item);
                    continue;
                }

                item.append(
                    heading,
                    create("p", event.message),
                    create(
                        "div",
                        event.delivery_status === "suppressed"
                            ? "Reminder suppressed: "
                                + date(event.suppressed_at)
                            : event.delivered_at
                            ? "Server accepted: "
                                + date(event.delivered_at)
                            : "Notification pending",
                        "muted"
                    ),
                    create(
                        "div",
                        `Event ${event.id} · `
                            + `${event.attempts} delivery attempt(s)`,
                        "muted"
                    )
                );

                target.append(item);
            }

        } catch {
            history = [];
            target.replaceChildren(create(
                "p", "Alarm history connection lost."
            ));

        } finally {
            historyBusy = false;
        }
    }

    function exportHistory() {

        const fields = publicHistory ? ["timestamp", "event", "label"] : [
            "id", "timestamp", "event", "priority",
            "message", "delivered_at", "attempts",
            "delivery_status", "suppressed_at"
        ];

        function quote(value) {
            let text = String(value ?? "");

            if (/^[=+@\-\t\r]/.test(text)) {
                text = "'" + text;
            }

            return '"' + text.replaceAll('"', '""') + '"';
        }

        const csv = [
            fields.join(","),
            ...history.map(event =>
                fields.map(
                    field => quote(event[field])
                ).join(",")
            )
        ].join("\r\n");

        const url = URL.createObjectURL(
            new Blob([csv], {type: "text/csv"})
        );

        const link = create("a");
        link.href = url;
        link.download = "sumppi-alarm-events.csv";
        link.click();

        setTimeout(() => URL.revokeObjectURL(url), 1000);
    }

    function open() {

        const active = location.hash === "#events";

        $("alarm-events-content").hidden = !active;

        if (active) {
            $("analysis-placeholder").hidden = true;
            refreshHistory();
        }
    }

    $("alarm-include-tests").addEventListener(
        "change", refreshHistory
    );

    $("alarm-history-limit").addEventListener(
        "change", refreshHistory
    );

    $("alarm-history-refresh").addEventListener(
        "click", refreshHistory
    );

    $("alarm-history-export").addEventListener(
        "click", exportHistory
    );

    window.addEventListener("hashchange", open);

    refresh();
    open();

    // Alarm monitoring remains visible even when
    // ordinary dashboard auto-refresh is disabled.
    setInterval(refresh, 5000);

    setInterval(() => {
        if (location.hash === "#events") {
            refreshHistory();
        }
    }, 15000);

})();
