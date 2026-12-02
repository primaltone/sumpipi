"use strict";

window.SumpPiOwner = (() => {

    let auth = null;
    let dialog;
    let body;
    let message;
    let roleLabel;
    let loginButton;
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
                    throw new Error("Private HTTPS required.");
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

        refreshAuth().then(changed);

        setInterval(async () => {
            const previous = auth?.role;

            await refreshAuth();

            if (previous !== auth?.role) changed();
        }, 30000);
    }

    return {initialize, attach};

})();
