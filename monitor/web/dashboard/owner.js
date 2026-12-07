"use strict";

window.SumpPiOwner = (() => {

    let auth = null;
    let dialog;
    let body;
    let message;
    let roleLabel;
    let loginButton;
    let updateConfigurationRole = () => {};
    let updateNotesRole = () => {};
    let updateHeartbeatRole = () => {};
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

        updateConfigurationRole();
        updateNotesRole();
        updateHeartbeatRole();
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

    function initializeConfiguration() {
        const section = document.getElementById("alarm-configuration");
        const form = document.getElementById("alarm-settings-form");
        const fields = document.getElementById("alarm-settings-fields");
        const action = document.getElementById("alarm-owner-login");
        const actions = document.getElementById("alarm-settings-actions");
        const feedback = document.getElementById("alarm-settings-feedback");
        const mode = document.getElementById("access-mode");
        const preview = document.getElementById("alarm-status-preview");
        const previewBody = document.getElementById("alarm-status-body");
        const next = document.getElementById("alarm-status-next");
        const controls = form.elements;
        let loaded = null;
        let saving = false;
        let generation = 0;
        let wasOwner = false;

        function updateCadence() {
            document.getElementById("weekday-row").hidden = controls.cadence.value !== "weekly";
            document.getElementById("month-row").hidden = controls.cadence.value !== "monthly";
        }

        function updateReminderLimit() {
            const limited = controls.water_offline_reminder_mode.value === "limited";
            document.getElementById("water-offline-reminder-cap").hidden = !limited;
            controls.water_offline_reminder_limit.disabled = !limited;
            controls.water_offline_reminder_limit.required = limited;
        }

        function fill() {
            if (!loaded) return;
            for (const [name, value] of Object.entries(loaded.alarms)) {
                const control = controls.namedItem(name);
                if (control.type === "checkbox") control.checked = value;
                else control.value = value;
            }
            for (const [name, value] of Object.entries(loaded.report)) {
                const control = controls.namedItem(name === "enabled" ? "report_enabled" : name);
                if (control.type === "checkbox") control.checked = value;
                else control.value = value;
            }
            controls.water_offline_reminder_mode.value =
                loaded.alarms.water_offline_reminder_limit == null ? "indefinite" : "limited";
            controls.critical_water_in.setCustomValidity("");
            updateCadence();
            updateReminderLimit();
        }

        updateConfigurationRole = () => {
            const owner = permitted("configure_alarms");
            if (wasOwner && !owner) {
                fill();
                preview.open = false;
                previewBody.replaceChildren();
                next.textContent = "";
            }
            wasOwner = owner;
            action.disabled = auth?.role !== "owner" && auth?.login_available !== true;
            action.textContent = auth?.role === "owner" ? "Sign out" : "Owner sign in";
            fields.disabled = !owner || !loaded || saving;
            actions.hidden = !owner || !loaded;
            preview.hidden = !permitted("configure_status_report");
            mode.textContent = owner ? "Owner access"
                : "Anyone can view these settings. Owner sign in unlocks editing.";
        };

        async function loadPage() {
            const active = location.hash === "#alarm-configuration";
            section.hidden = !active;
            const token = ++generation;
            if (!active) return;
            document.getElementById("analysis-placeholder").hidden = true;
            setText("detail-description", "Water alarms, sensor outage alerts and scheduled reports");
            loaded = null;
            updateConfigurationRole();
            feedback.textContent = "Loading settings…";
            fields.hidden = true;
            try {
                const result = await request("/alarms/configuration");
                if (token !== generation) return;
                loaded = result;
                setWaterThresholds(result.alarms);
                fields.hidden = false;
                fill();
                feedback.textContent = "";
                updateConfigurationRole();
            } catch (error) {
                if (token === generation) feedback.textContent = error.message;
            }
        }

        async function loadStatusPreview() {
            next.textContent = "";
            try {
                const report = await request("/owner/status-report");
                if (!permitted("configure_status_report")) return;
                const schedule = report.due_today
                    ? (report.delivery_enabled ? "Today's report is due."
                        : "Enable delivery and save to start today's report.")
                    : (report.delivery_enabled ? "Next scheduled report: "
                        : "Next scheduled report if enabled: ") + reportDate(report.next_occurrence);
                const last = report.latest_delivery;
                const delivery = last?.outcome === "sent" && last.sent_at
                    ? "Last report sent: " + reportDate(last.sent_at)
                    : last ? "Last scheduled delivery could not be confirmed."
                    : "No scheduled report sent yet.";
                next.textContent = schedule + " " + delivery;
                const content = node("div");
                await renderStatusPreview(content, report);
                if (permitted("configure_status_report")) {
                    previewBody.replaceChildren(...content.childNodes);
                }
            } catch (error) {
                if (permitted("configure_status_report")) previewBody.textContent = error.message;
            }
        }

        action.addEventListener("click", () => {
            if (auth?.role === "owner") logout();
            else login();
        });
        preview.addEventListener("toggle", () => {
            if (preview.open && permitted("configure_status_report")) loadStatusPreview();
        });
        controls.cadence.addEventListener("change", updateCadence);
        controls.water_offline_reminder_mode.addEventListener("change", () => {
            if (controls.water_offline_reminder_limit.value === "") {
                controls.water_offline_reminder_limit.value = "3";
            }
            updateReminderLimit();
        });
        form.addEventListener("input", () => {
            controls.critical_water_in.setCustomValidity("");
            feedback.textContent = "";
        });
        document.getElementById("alarm-settings-discard").addEventListener("click", () => {
            if (saving || !permitted("configure_alarms")) return;
            fill();
            feedback.textContent = "Unsaved changes discarded.";
        });
        form.addEventListener("submit", async event => {
            event.preventDefault();
            if (saving || !loaded || !permitted("configure_alarms")) return;
            if (controls.critical_water_in.valueAsNumber <= controls.high_water_in.valueAsNumber) {
                controls.critical_water_in.setCustomValidity("Choose a value above the high-water threshold.");
                controls.critical_water_in.reportValidity();
                return;
            }
            const token = generation;
            const payload = {
                alarm_revision: loaded.alarm_revision,
                report_revision: loaded.report_revision,
                alarms: {
                    high_water_in: controls.high_water_in.valueAsNumber,
                    critical_water_in: controls.critical_water_in.valueAsNumber,
                    high_enabled: controls.high_enabled.checked,
                    critical_enabled: controls.critical_enabled.checked,
                    offline_enabled: controls.offline_enabled.checked,
                    water_offline_enabled: controls.water_offline_enabled.checked,
                    water_fault_enabled: controls.water_fault_enabled.checked,
                    pump_ineffective_enabled: controls.pump_ineffective_enabled.checked,
                    pump_ineffective_attempts: controls.pump_ineffective_attempts.valueAsNumber,
                    pump_ineffective_drawdown_in: controls.pump_ineffective_drawdown_in.valueAsNumber,
                    pump_unusual_enabled: controls.pump_unusual_enabled.checked,
                    pump_unusual_cycles: controls.pump_unusual_cycles.valueAsNumber,
                    pump_unusual_runtime_seconds: controls.pump_unusual_runtime_seconds.valueAsNumber,
                    water_offline_delay_seconds: controls.water_offline_delay_seconds.valueAsNumber,
                    water_offline_recovery_seconds: controls.water_offline_recovery_seconds.valueAsNumber,
                    water_offline_reminder_seconds: controls.water_offline_reminder_seconds.valueAsNumber,
                    water_offline_reminder_limit: controls.water_offline_reminder_mode.value === "limited"
                        ? controls.water_offline_reminder_limit.valueAsNumber : null,
                    offline_minutes: controls.offline_minutes.valueAsNumber,
                },
                report: {
                    enabled: controls.report_enabled.checked,
                    cadence: controls.cadence.value,
                    time: controls.time.value,
                    weekday: Number(controls.weekday.value),
                    month_day: controls.month_day.valueAsNumber,
                }
            };
            saving = true;
            updateConfigurationRole();
            try {
                const result = await request("/owner/alarm-settings", "PUT", payload);
                setWaterThresholds(result.alarms);
                if (token === generation) {
                    loaded = result;
                    fill();
                    feedback.textContent = "Settings saved.";
                    if (preview.open && permitted("configure_status_report")) loadStatusPreview();
                }
            } catch (error) {
                if (token === generation) feedback.textContent = error.message;
            } finally {
                saving = false;
                updateConfigurationRole();
            }
        });
        window.addEventListener("hashchange", loadPage);
        loadPage();
    }

    function initializeNotes() {
        const panel = document.getElementById("general-notes");
        const list = document.getElementById("notes-list");
        const form = document.getElementById("notes-form");
        const add = document.getElementById("notes-add");
        const signIn = document.getElementById("notes-owner-login");
        const feedback = document.getElementById("notes-feedback");
        const fields = form.elements;
        let editing = null;
        let notes = [];
        let saving = false;

        function showForm(note) {
            if (!permitted("manage_notes") || saving) return;
            editing = note;
            fields.event_local.value = note?.event_local ?? "";
            fields.title.value = note?.title ?? "";
            fields.body.value = note?.body ?? "";
            form.hidden = false;
            fields.event_local.focus();
        }

        function render() {
            const owner = permitted("manage_notes");
            signIn.hidden = owner || auth?.login_available !== true;
            add.hidden = !owner;
            if (!owner) form.hidden = true;
            list.replaceChildren();
            for (const note of notes) {
                const item = node("article");
                item.className = "alarm-event";
                const heading = node("div");
                heading.className = "alarm-event-heading";
                const time = node("time", note.event_local.replace("T", " ") + " Eastern");
                time.dateTime = note.event_local;
                heading.append(node("strong", note.title), time);
                item.append(heading, node("p", note.body));
                if (owner) {
                    item.append(
                        button("Edit", () => showForm(note)),
                        button("Delete", () => {
                            if (window.confirm("Delete this note?")) {
                                save("/owner/notes/" + note.id, "DELETE", {revision: note.revision});
                            }
                        })
                    );
                }
                list.append(item);
            }
            if (!notes.length) list.append(node("p", "No notes yet."));
        }

        async function load() {
            try {
                notes = (await request("/notes")).notes;
                render();
            } catch (error) {
                list.textContent = error.message;
            }
        }

        async function save(path, method, value) {
            if (!permitted("manage_notes") || saving) return;
            saving = true;
            feedback.textContent = "";
            try {
                await request(path, method, value);
                form.hidden = true;
                await load();
                feedback.textContent = method === "DELETE" ? "Note deleted." : "Note saved.";
            } catch (error) {
                feedback.textContent = error.message;
            } finally {
                saving = false;
            }
        }

        signIn.addEventListener("click", login);
        add.addEventListener("click", () => showForm(null));
        document.getElementById("notes-cancel").addEventListener("click", () => {
            form.hidden = true;
        });
        form.addEventListener("submit", event => {
            event.preventDefault();
            const value = {
                event_local: fields.event_local.value,
                title: fields.title.value,
                body: fields.body.value
            };
            if (editing) {
                save("/owner/notes/" + editing.id, "PUT", {...value, revision: editing.revision});
            } else {
                save("/owner/notes", "POST", value);
            }
        });

        const navigate = () => {
            panel.hidden = location.hash !== "#events";
            if (!panel.hidden) load();
        };
        updateNotesRole = render;
        window.addEventListener("hashchange", navigate);
        navigate();
    }

    function initializeHeartbeat() {
        const section = document.getElementById("heartbeat-configuration");
        const form = document.getElementById("heartbeat-form");
        const fields = document.getElementById("heartbeat-fields");
        const status = document.getElementById("heartbeat-status");
        const feedback = document.getElementById("heartbeat-feedback");
        const clear = document.getElementById("heartbeat-clear");
        const controls = form.elements;
        let loaded = null;
        let saving = false;
        let generation = 0;

        function fill(settings) {
            loaded = settings;
            controls.enabled.checked = settings.enabled;
            controls.ping_url.value = "";
            clear.hidden = !settings.configured;
            const outcomes = {
                accepted: "Latest check-in accepted.",
                alarm_heartbeat_stale: "Check-in withheld because the local alarm heartbeat is stale.",
                delivery_failed: "Healthchecks.io did not accept the latest check-in.",
                invalid_configuration: "The saved check-in URL is invalid."
            };
            status.textContent = !settings.configured ? "No URL saved."
                : !settings.enabled ? "Check-ins disabled."
                : outcomes[settings.last_outcome] ?? "Waiting for the first check-in.";
            if (settings.last_success) {
                status.textContent += " Last accepted " + reportDate(settings.last_success) + ".";
            }
            fields.disabled = false;
        }

        async function load() {
            const visible = location.hash === "#alarm-configuration" && permitted("configure_alarms");
            section.hidden = !visible;
            if (!visible) {
                ++generation;
                loaded = null;
                form.reset();
                fields.disabled = true;
                feedback.textContent = "";
                return;
            }
            if (loaded || saving) return;
            const token = ++generation;
            fields.disabled = true;
            feedback.textContent = "Loading heartbeat settings...";
            try {
                const result = await request("/owner/heartbeat");
                if (token !== generation) return;
                fill(result);
                feedback.textContent = "";
            } catch (error) {
                if (token === generation) feedback.textContent = error.message;
            }
        }

        async function save(enabled, url) {
            if (!loaded || saving || !permitted("configure_alarms")) return;
            saving = true;
            const token = generation;
            fields.disabled = true;
            feedback.textContent = "";
            controls.ping_url.value = "";
            try {
                const result = await request("/owner/heartbeat", "PUT", {
                    revision: loaded.revision, enabled, ping_url: url
                });
                if (token === generation) {
                    fill(result);
                    feedback.textContent = "Heartbeat settings saved.";
                }
            } catch (error) {
                if (token === generation) feedback.textContent = error.message;
            } finally {
                saving = false;
                if (token === generation && loaded) fields.disabled = false;
                else if (!section.hidden && !loaded) load();
            }
        }

        form.addEventListener("submit", event => {
            event.preventDefault();
            save(controls.enabled.checked, controls.ping_url.value.trim() || null);
        });
        clear.addEventListener("click", () => {
            if (window.confirm("Remove the saved check-in URL and stop sending check-ins?")) {
                save(false, "");
            }
        });
        updateHeartbeatRole = load;
        window.addEventListener("hashchange", load);
        load();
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

        toolbar.append(roleLabel, loginButton);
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

        initializeConfiguration();
        initializeNotes();
        initializeHeartbeat();
        refreshAuth().then(changed);

        setInterval(async () => {
            const previous = auth?.role;

            await refreshAuth();

            if (previous !== auth?.role) changed();
        }, 30000);
    }

    return {initialize, attach};

})();
