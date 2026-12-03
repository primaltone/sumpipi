"use strict";

const precipitationStyle = (() => {

    const styles = {
        rain: ["#60a5fa", "Rain"],
        rain_likely: ["#60a5fa", "Rain likely"],
        snow: ["#dbeafe", "Snow"],
        snow_present: ["#dbeafe", "Snow recorded"],
        mixed: ["#a78bfa", "Mixed types"],
        ice: ["#efb34f", "Freezing precipitation"],
        unknown: ["#94a3b8", "Type uncertain"],
        none: ["#64748b", "No precipitation"]
    };

    const uncertain = {base: "#334155", stripe: "#a5b4fc"};

    function color(type) {
        return (styles[type] ?? styles.unknown)[0];
    }

    function label(type) {
        return (styles[type] ?? styles.unknown)[1];
    }

    function combined(types) {
        const unique = new Set(
            [...types].filter(type => type !== "none")
        );

        if (!unique.size) return "none";

        if (unique.has("unknown")) return "unknown";
        if (unique.has("rain_likely") && [...unique].every(
            type => type === "rain" || type === "rain_likely"
        )) return "rain_likely";

        if (unique.size > 1) return "mixed";

        return [...unique][0];
    }

    function legend(container, historical = false) {

        const row = document.createElement("div");
        row.className = "precipitation-legend";

        const types = historical
            ? ["rain_likely", "snow_present", "unknown"]
            : ["rain", "snow", "mixed", "ice", "unknown"];

        for (const type of types) {

            const item = document.createElement("span");

            const swatch = document.createElement("i");
            swatch.style.background = type === "unknown" && !historical
                ? `repeating-linear-gradient(135deg, ${uncertain.base} 0 4px, ${uncertain.stripe} 4px 6px)`
                : color(type);

            item.append(
                swatch,
                document.createTextNode(label(type))
            );

            row.append(item);
        }

        container.append(row);
    }

    function accumulation(series, start, end) {

        const selected = (series ?? [])
            .filter(p =>
                p.end_epoch > start
                && p.start_epoch < end
            )
            .sort((a, b) =>
                a.start_epoch - b.start_epoch
            );

        let total = 0;
        let cursor = start;
        let complete = true;
        let count = 0;

        for (const point of selected) {

            if (point.start_epoch > cursor) {
                complete = false;
            }

            if (count && point.start_epoch < cursor) {
                return {
                    total: null,
                    complete: false,
                    count: 0
                };
            }

            if (Number.isFinite(point.value)
                && point.value >= 0) {

                total += point.value;
                count++;

            } else {
                complete = false;
            }

            cursor = Math.max(
                cursor, point.end_epoch
            );
        }

        if (cursor < end) complete = false;

        return {
            total: count ? total : null,
            complete,
            count
        };
    }

    return {
        color, label, combined,
        legend, accumulation, uncertain
    };

})();
