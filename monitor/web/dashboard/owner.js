"use strict";

window.SumpPiOwner = (() => {

    let auth = null;
    let dialog;
    let body;
    let message;
    let roleLabel;
    let loginButton;
    let statusReportButton;
    let selected = null;
    let busy = false;

    function node(tag, text) {
        const result = document.createElement(tag);
        if (text !== undefined) result.textContent = text;
        return result;
    }

    function button(text, action) {
        const result = node("button", text);
        result.type = "button";
        result.addEventListener("click", action);
        return result;
    }

    function permitted(permission) {
        return auth?.role === "owner"
            && auth.permissions?.[permission] === true;
    }

    async function request(path, method = "GET", payload) {
        const headers = {};

        if (method !== "GET") {
            headers["Content-Type"] = "application/json";

            if (auth?.csrf_token) {
                headers["X-CSRF-Token"] = auth.csrf_token;
            }
        }

        const response = await fetch(`/api/v1${path}`, {
            method,
            headers,
            credentials: "same-origin",
            cache: "no-store",
            signal: AbortSignal.timeout(8000),
            body: method === "GET"
                ? undefined : JSON.stringify(payload ?? {})
        });

        const result = await response.json();

        if (!response.ok) {
            if (response.status === 401
                && path !== "/auth/login") {
                auth = null;
                updateRole();

                if (dialog.open) dialog.close();
            }

            throw new Error(
                result.error?.message
                    || `HTTP ${response.status}`
            );
        }

        if (result.schema_version !== 1) {
            throw new Error("Unsupported API schema");
        }

        return result;
    }

    function updateRole() {
        if (!roleLabel) return;

        roleLabel.textContent =
            auth?.role === "owner"
                ? "Owner access"
                : "Guest — read-only access";

        loginButton.textContent =
            auth?.role === "owner"
                ? "Sign out" : "Owner sign in";

        loginButton.disabled =
            auth?.role !== "owner"
                && auth?.login_available !== true;

        statusReportButton.hidden = !permitted("configure_status_report");
    }

    async function refreshAuth() {
        const previous = auth?.role;

        try {
            auth = await request("/auth/status");
        } catch {
            auth = null;
        }

        updateRole();

        if (previous === "owner"
            && auth?.role !== "owner"
            && dialog?.open) {
            dialog.close();
        }

        return auth;
    }

    function changed() {
        window.dispatchEvent(
            new Event("sumppi-owner-changed")
        );
    }

    function open(title) {
        body.replaceChildren(node("h3", title));
        message.textContent = "";

        if (!dialog.open) dialog.showModal();
    }

    async function run(action) {
        if (busy) return;

        busy = true;
        message.textContent = "";

        const controls = [...body.querySelectorAll(
            "button, input, textarea, select"
        )];

        const previous = controls.map(control =>
            control.disabled
        );

        controls.forEach(control => {
            control.disabled = true;
        });

        try {
            await action();
        } catch (error) {
            message.textContent = error.message;
        } finally {
            controls.forEach((control, index) => {
                control.disabled = previous[index];
            });

            busy = false;
        }
    }

    function login() {
        open("Owner sign in");

        const password = node("input");
        password.type = "password";
        password.autocomplete = "current-password";
        password.maxLength = 256;
        password.setAttribute("aria-label", "Owner password");

        const form = node("form");
        const submit = node("button", "Sign in");
        submit.type = "submit";

        form.append(password, submit);

        form.addEventListener("submit", event => {
            event.preventDefault();

            const value = password.value;
            password.value = "";

            run(async () => {
                if (location.protocol !== "https:") {
                    throw new Error("HTTPS required.");
                }

                await request("/auth/login", "POST", {
                    password: value
                });

                await refreshAuth();

                if (auth?.role !== "owner") {
                    throw new Error(
                        "Owner session could not be verified."
                    );
                }

                dialog.close();
                changed();
            });
        });

        body.append(form);
        password.focus();
    }

    async function logout() {
        open("Sign out");

        await run(async () => {
            await request("/auth/logout", "POST");

            auth = null;
            selected = null;
            updateRole();
            dialog.close();

            await refreshAuth();
            changed();
        });
    }

    async function notes(target, incidentId) {
        const result = await request(
            `/owner/incidents/${incidentId}/notes`
        );

        target.replaceChildren();

        if (!result.notes.length) {
            target.append(node("p", "No maintenance notes."));
            return;
        }

        for (const note of result.notes) {
            const item = node("article");
            const timestamp = new Date(note.created_at);

            item.append(
                node("small", timestamp.toLocaleString()),
                node("p", note.note)
            );

            target.append(item);
        }
    }

    async function manage(row) {
        await refreshAuth();

        if (auth?.role !== "owner") {
            login();
            return;
        }

        selected = row.id;

        open(`Manage incident #${row.id}`);

        const prefix = `/owner/incidents/${row.id}`;

        body.append(node(
            "p",
            `${row.category} · ${row.current_severity}`
        ));

        if (!row.recovered_at) {
            const acknowledge = button(
                row.acknowledged_at
                    ? "Acknowledged"
                    : "Acknowledge incident",
                () => run(async () => {
                    await request(
                        `${prefix}/acknowledge`, "POST"
                    );

                    dialog.close();
                    changed();
                })
            );

            acknowledge.disabled =
                Boolean(row.acknowledged_at)
                || !permitted("acknowledge_incidents");

            body.append(acknowledge);
        }

        if (
            !row.recovered_at
            && row.category === "water"
            && row.current_severity === "high"
        ) {
            const silenceLabel = node(
                "p", "Checking reminder status..."
            );

            const duration = node("select");
            duration.setAttribute(
                "aria-label", "Silence duration"
            );

            for (const minutes of [15, 30, 60]) {
                const option = node(
                    "option", `${minutes} minutes`
                );

                option.value = String(minutes);
                duration.append(option);
            }

            const silence = button(
                "Silence routine reminders",
                () => run(async () => {
                    await request(`${prefix}/silence`, "POST", {
                        minutes: Number(duration.value)
                    });

                    dialog.close();
                    changed();
                })
            );

            const resume = button(
                "Resume reminders",
                () => run(async () => {
                    await request(`${prefix}/resume`, "POST");

                    dialog.close();
                    changed();
                })
            );

            silence.disabled = true;
            resume.disabled = true;

            body.append(
                node("h4", "Routine reminders"),
                silenceLabel,
                duration,
                silence,
                resume,
                node("p",
                    "Critical alarms, faults and recovery "
                    + "notifications remain enabled.")
            );

            try {
                const result = await request(
                    `${prefix}/silence`
                );

                if (selected !== row.id || !dialog.open) return;

                silenceLabel.textContent =
                    result.expires_at_epoch
                        ? "Silenced until "
                            + new Date(
                                result.expires_at_epoch * 1000
                            ).toLocaleString()
                        : "Routine reminders enabled";

                silence.disabled =
                    !permitted("silence_reminders");

                resume.disabled =
                    !permitted("silence_reminders")
                    || !result.expires_at_epoch;

            } catch (error) {
                silenceLabel.textContent = error.message;
            }
        }

        if (!dialog.open || selected !== row.id) return;

        const note = node("textarea");
        note.rows = 4;
        note.maxLength = 2000;
        note.placeholder = "Inspection or maintenance details";
        note.setAttribute("aria-label", "Maintenance note");

        const archive = node("div");

        const add = button(
            "Add maintenance note",
            () => run(async () => {
                if (!note.value.trim()) {
                    throw new Error("Enter a note first.");
                }

                await request(`${prefix}/notes`, "POST", {
                    note: note.value.trim()
                });

                note.value = "";

                await notes(archive, row.id);
                changed();
            })
        );

        add.disabled = !permitted("add_incident_notes");

        body.append(
            node("h4", "Private maintenance notes"),
            note, add, archive
        );

        try {
            await notes(archive, row.id);
        } catch (error) {
            archive.textContent = error.message;
        }
    }

    function attach(item, row) {
        const control = button(
            "Manage incident",
            () => manage(row)
        );

        control.disabled = auth?.role !== "owner";
        control.className = "owner-incident-control";

        if (control.disabled) {
            control.title = "Owner authentication required";
        }

        item.append(control);
    }

    function reportDate(value) {
        return new Date(value).toLocaleString("en-US", {
            timeZone: "America/New_York",
            year: "numeric", month: "short", day: "numeric",
            hour: "numeric", minute: "2-digit", timeZoneName: "short"
        });
    }

    function reportActivity(payload) {
        const rows = payload?.points;

        if (!Array.isArray(rows) || !rows.length) {
            return "Pump activity unavailable.";
        }

        const recorded = rows.some(p => p.activity_records > 0
            || p.cycle_count > 0 || p.runtime_ms > 0);
        const complete = payload.range_coverage?.coverage_status === "complete";

        if (!recorded && !complete) {
            return "Pump usage unknown for this interval.";
        }

        const total = field => rows.reduce((sum, row) =>
            sum + (Number.isFinite(row[field]) ? row[field] : 0), 0);
        const totals = `${number(total("cycle_count"), 0)} cycles · `
            + `${number(total("runtime_seconds") / 60, 1)} min runtime · `
            + `${number(total("estimated_gallons"), 0)} gal estimated`;

        return complete ? totals : `${totals} recorded · Coverage incomplete`;
    }

    async function renderStatusPreview(preview, schedule) {
        const iso = epoch => new Date(epoch * 1000).toISOString().replace(".000", "");
        const start = schedule.preview_start_epoch;
        const end = schedule.preview_end_epoch;
        const history = (a, b) => request("/pump/activity?" + new URLSearchParams({
            start: iso(a), end: iso(b), resolution: "1d"
        }));

        preview.textContent = "Loading status preview…";

        const [live, current, previous, alarm, cycle] = (await Promise.allSettled([
            request("/live"),
            history(start, end),
            history(schedule.comparison_start_epoch, start),
            request("/alarms/status"),
            fetch("/index.php?last_cycle=1", {
                cache: "no-store", signal: AbortSignal.timeout(8000)
            }).then(response => {
                if (!response.ok) throw new Error("Last cycle unavailable");
                return response.json();
            }).then(result => result.last_cycle)
        ])).map(result => result.value);

        const sensor = (reading, value) => {
            const age = Number.isFinite(reading?.age_seconds)
                ? ` · Updated ${Math.max(0, Math.floor(reading.age_seconds))} seconds ago`
                : "";
            const status = reading?.measurement_quality === "suspect"
                ? "suspect" : reading?.status;
            return value && status === "ok" ? value + age
                : value && (status === "stale" || status === "suspect")
                    ? `${value} · ${status}${age}`
                    : "Unavailable";
        };
        const sump = live?.sump;
        const environment = live?.environment;
        const height = sump?.data?.water_height_in;
        const temperature = environment?.data?.temperature_f;
        const humidity = environment?.data?.humidity_percent;

        preview.replaceChildren(
            node("h4", "Status preview"),
            node("p", `Water level: ${sensor(sump, Number.isFinite(height)
                ? `${number(height, 2)} in` : null)}`),
            node("p", `Environment: ${sensor(environment,
                Number.isFinite(temperature) && Number.isFinite(humidity)
                    ? `${number(temperature, 1)} °F · ${number(humidity, 1)}% humidity`
                    : null)}`),
            node("p", "Last cycle: " + (Number.isFinite(cycle?.epoch)
                && Number.isFinite(cycle?.duration)
                ? `${reportDate(iso(cycle.epoch))} · ${number(cycle.duration, 1)} s`
                : "Unavailable")),
            node("p", "Active alarms: " + (alarm?.status === "ok"
                && Number.isInteger(alarm.active_alarms) ? alarm.active_alarms : "Unavailable")),
            node("p", `Preview interval (${reportDate(iso(start))} to ${reportDate(iso(end))}): `
                + reportActivity(current)),
            node("p", `Previous equivalent interval: ${reportActivity(previous)}`)
        );
    }

    function statusReport() {
        open("Periodic status report");

        run(async () => {
            let report = await request("/owner/status-report");

            function select(options, value) {
                const control = node("select");
                for (const [key, title] of options) {
                    const option = node("option", title);
                    option.value = key;
                    control.append(option);
                }
                control.value = value;
                return control;
            }

            function field(title, input) {
                const label = node("label", title + " ");
                label.append(input);
                const row = node("p");
                row.append(label);
                return row;
            }

            const cadence = select([
                ["daily", "Daily"], ["weekly", "Weekly"], ["monthly", "Monthly"]
            ], report.settings.cadence);
            const time = node("input");
            time.type = "time";
            time.setAttribute("step", "60");
            time.value = report.settings.time;
            const weekday = select(
                ["Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday", "Sunday"]
                    .map((day, i) => [i + 1, day]), report.settings.weekday);
            const monthDay = select(Array.from({length: 31}, (_, i) => [i + 1, i + 1]),
                report.settings.month_day);
            const weekdayRow = field("Weekday", weekday);
            const monthRow = field("Day of month", monthDay);
            const enabled = node("input");
            enabled.type = "checkbox";
            enabled.checked = report.settings.enabled === true;
            const delivery = node("p");
            const lastDelivery = node("p");
            const next = node("p");
            const preview = node("article");

            function updateCadence() {
                weekdayRow.hidden = cadence.value !== "weekly";
                monthRow.hidden = cadence.value !== "monthly";
            }

            function updateNext() {
                delivery.textContent = report.delivery_enabled
                    ? "Scheduled delivery is enabled." : "Scheduled notifications are disabled.";
                if (report.due_today) {
                    next.textContent = report.delivery_enabled
                        ? "Today's report is due. It will be picked up on the next scheduler check."
                        : "Enable delivery and save to start today's report.";
                } else {
                    const label = report.delivery_enabled
                        ? "Next scheduled report" : "Next scheduled report if enabled";
                    next.textContent = `${label}: ${reportDate(report.next_occurrence)}`;
                }
                const last = report.latest_delivery;
                lastDelivery.textContent = last?.outcome === "sent" && last.sent_at
                    ? `Last report sent: ${reportDate(last.sent_at)}`
                    : last ? "Last scheduled delivery could not be confirmed."
                        : "No scheduled report sent yet.";
            }

            cadence.addEventListener("change", updateCadence);
            updateCadence();
            updateNext();

            const form = node("form");
            const save = node("button", "Save schedule");
            save.type = "submit";
            form.append(field("Cadence", cadence), field("Time (Eastern)", time),
                weekdayRow, monthRow, field("Enable scheduled notifications", enabled), save);
            form.addEventListener("submit", event => {
                event.preventDefault();
                run(async () => {
                    report = await request("/owner/status-report", "PUT", {
                        revision: report.revision,
                        settings: {
                            cadence: cadence.value, time: time.value,
                            weekday: Number(weekday.value), month_day: Number(monthDay.value),
                            enabled: enabled.checked
                        }
                    });
                    updateNext();
                    message.textContent = "Schedule saved.";
                    await renderStatusPreview(preview, report);
                });
            });

            body.append(delivery, form, next, lastDelivery, preview);
            await renderStatusPreview(preview, report);
        });
    }

    function initialize() {
        const panel = document.getElementById(
            "incident-history-panel"
        );

        if (!panel) return;

        const toolbar = node("div");
        toolbar.className = "alarm-history-controls";

        roleLabel = node("span", "Guest — read-only access");

        loginButton = button("Owner sign in", () => {
            if (auth?.role === "owner") logout();
            else login();
        });

        loginButton.disabled = true;

        statusReportButton = button("Status report", statusReport);
        statusReportButton.hidden = true;

        toolbar.append(roleLabel, loginButton, statusReportButton);
        panel.prepend(toolbar);

        dialog = node("dialog");
        dialog.className = "owner-dialog";

        body = node("div");

        message = node("p");
        message.setAttribute("role", "status");

        dialog.append(
            body,
            message,
            button("Close", () => {
                if (!busy) dialog.close();
            })
        );

        dialog.addEventListener("cancel", event => {
            if (busy) event.preventDefault();
        });

        dialog.addEventListener("close", () => {
            selected = null;
            body.replaceChildren();
            message.textContent = "";
        });

        document.body.append(dialog);

        refreshAuth().then(changed);

        setInterval(async () => {
            const previous = auth?.role;

            await refreshAuth();

            if (previous !== auth?.role) changed();
        }, 30000);
    }

    return {initialize, attach};

})();
