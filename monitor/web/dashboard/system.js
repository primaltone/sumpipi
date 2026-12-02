"use strict";

(() => {

    const key = "sumppi.preferences.v1";

    const defaults = {
        waterRange: "7d",
        resolution: "auto",
        liveRefresh: "enabled"
    };

    function preferences() {
        let saved = {};

        try {
            saved = JSON.parse(
                localStorage.getItem(key) || "{}"
            ) || {};
        } catch {
            // Storage unavailable or invalid.
        }

        return {
            waterRange:
                ["7d", "30d"].includes(saved.waterRange)
                    ? saved.waterRange
                    : defaults.waterRange,

            resolution:
                ["auto", "15m", "1h", "1d"]
                    .includes(saved.resolution)
                    ? saved.resolution
                    : defaults.resolution,

            liveRefresh:
                ["enabled", "disabled"]
                    .includes(saved.liveRefresh)
                    ? saved.liveRefresh
                    : defaults.liveRefresh
        };
    }

    function showPreferences() {
        const p = preferences();

        $("setting-water-range").value = p.waterRange;
        $("setting-resolution").value = p.resolution;
        $("setting-live-refresh").value = p.liveRefresh;
    }

    function savePreferences(reset = false) {
        const p = reset ? defaults : {
            waterRange: $("setting-water-range").value,
            resolution: $("setting-resolution").value,
            liveRefresh: $("setting-live-refresh").value
        };

        try {
            localStorage.setItem(key, JSON.stringify(p));

            showPreferences();

            setText("settings-status",
                "Preferences saved. Reloading dashboard..."
            );

            location.reload();

        } catch {
            setText("settings-status",
                "Unable to save browser preferences."
            );
        }
    }

    function age(sensor) {
        return Number.isFinite(sensor?.age_seconds)
            ? `${number(sensor.age_seconds, 1)} s`
            : "--";
    }

    let statusGeneration = 0;

    async function refreshSystem() {
        const generation = ++statusGeneration;

        const fields = [
            "system-api-status",
            "system-api-time",
            "system-water-status",
            "system-water-quality",
            "system-water-age",
            "system-env-status",
            "system-env-age",
            "system-recon-status",
            "system-recon-version",
            "system-recon-id",
            "system-recon-time",
            "system-forecast-status",
            "system-forecast-points"
        ];

        for (const id of fields) {
            setText(id, "--");
        }

        setText("system-updated", "Checking status...");

        const results = await Promise.allSettled([
            api("/health"),
            api("/live"),
            api("/pump/statistics"),
            api("/weather/forecast")
        ]);

        if (generation !== statusGeneration) return;

        const [health, live, reconstruction, forecast] =
            results.map(result =>
                result.status === "fulfilled"
                    ? result.value : null
            );

        setText("system-api-status",
            health?.status === "ok"
                ? "Operational" : "Unavailable"
        );

        $("system-api-status").className =
            health?.status === "ok"
                ? "metric good" : "metric warning";

        setText("system-api-time",
            health?.generated_at
        );

        setText("system-water-status",
            live?.sump?.status
        );

        setText("system-water-quality",
            live?.sump?.measurement_quality
        );

        setText("system-water-age", age(live?.sump));

        setText("system-env-status",
            live?.environment?.status
        );

        setText("system-env-age", age(live?.environment));

        setText("system-recon-status",
            reconstruction?.status
        );

        setText("system-recon-version",
            reconstruction?.algorithm_version
        );

        setText("system-recon-id",
            reconstruction?.reconstruction_run_id
        );

        setText("system-recon-time",
            reconstruction?.completed_at
        );

        setText("system-forecast-status",
            forecast?.status
        );

        setText("system-forecast-points",
            forecast?.points?.length
        );

        setText("system-updated",
            "Checked " + new Date().toLocaleTimeString()
        );
    }

    function openSystemPage() {
        const page = location.hash.slice(1);

        $("settings-content").hidden = page !== "settings";
        $("system-content").hidden = page !== "system";

        if (page === "settings" || page === "system") {
            $("analysis-placeholder").hidden = true;
            $("analysis-content").hidden = true;

            setText("detail-description",
                page === "settings"
                    ? "Browser preferences and monitoring parameters"
                    : "Operational status and data availability"
            );
        }

        if (page === "settings") {
            showPreferences();
        }

        if (page === "system") {
            refreshSystem();
        }
    }

    $("settings-save").addEventListener(
        "click", () => savePreferences()
    );

    $("settings-reset").addEventListener(
        "click", () => savePreferences(true)
    );

    $("system-refresh").addEventListener(
        "click", refreshSystem
    );

    window.addEventListener("hashchange", openSystemPage);

    openSystemPage();

})();
