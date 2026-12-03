<?php
date_default_timezone_set('America/New_York');

function readSensor($name, $pattern, $maxAge) {
    $path = __DIR__ . '/rt_stats/' . $name;
    $result = [
        'status' => 'unavailable',
        'age' => null,
        'data' => null
    ];

    $handle = @fopen($path, 'r');

    if (!$handle) {
        return $result;
    }

    $raw = stream_get_contents($handle, 1025);
    $stat = fstat($handle);
    fclose($handle);

    if (!$stat || $raw === false ||
        strlen($raw) > 1024 ||
        !preg_match($pattern, trim($raw), $matches)) {
        $result['status'] = 'invalid';
        return $result;
    }

    $age = time() - $stat['mtime'];

    $result['age'] = $age;
    $result['status'] = $age < -2
        ? 'clock error'
        : ($age > $maxAge ? 'stale' : 'ok');

    $result['data'] = $matches;

    return $result;
}


function lastPumpCycle($current) {
    if (!$current) {
        return null;
    }

    $key = $current['cycles'] . ':' . $current['runtime'];
    $cache = '/var/cache/sumppi/last-cycle.json';

    $saved = json_decode(
        @file_get_contents($cache) ?: 'null', true
    );

    if (is_array($saved) &&
        ($saved['key'] ?? null) === $key &&
        time() - ($saved['checked'] ?? 0) < 300) {
        return $saved['result'];
    }

    $pattern = '/^(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}) water height: -?\d+(?:\.\d+)?" sump run time: (\d+(?:\.\d+)?)s sump cycles: (\d+)$/D';

    $newer = null;
    $result = null;
    $finished = false;

    // Search at most seven daily logs,
    // reading backward in 64 KB blocks.
    for ($day = 0; $day < 7 && !$finished; $day++) {
        $date = date('Y-m-d', strtotime("-$day days"));
        $path = "/home/pi/logs/$date/sump_distance.txt";
        $fp = @fopen($path, 'rb');

        if (!$fp) {
            $newer = null;
            continue;
        }

        fseek($fp, 0, SEEK_END);
        $pos = ftell($fp);
        $carry = '';

        // Limit the search to 16 MB per daily file.
        $limit = max(0, $pos - 16777216);

        while ($pos > $limit && !$finished) {
            $size = min(65536, $pos - $limit);
            $pos -= $size;

            fseek($fp, $pos);
            $chunk = fread($fp, $size);

            if ($chunk === false) {
                break;
            }

            $lines = explode("\n", $chunk . $carry);
            $carry = $pos > 0 ? array_shift($lines) : '';

            foreach (array_reverse($lines) as $line) {
                if (!preg_match($pattern, trim($line), $m)) {
                    continue;
                }

                $record = [
                    'timestamp' => $m[1],
                    'runtime' => (float)$m[2],
                    'cycles' => $m[3]
                ];

                if ($record['cycles'] === $current['cycles'] &&
                    abs($record['runtime'] -
                        $current['runtime']) < 0.005) {
                    $newer = $record;
                    continue;
                }

                if ($newer === null) {
                    continue;
                }

                $duration = round(
                    $newer['runtime'] - $record['runtime'], 2
                );

                $epoch = strtotime($newer['timestamp']);

                if ((int)$newer['cycles'] -
                    (int)$record['cycles'] === 1 &&
                    $duration > 0 &&
                    $epoch !== false) {

                    $result = [
                        'timestamp' => $newer['timestamp'],
                        'epoch' => $epoch,
                        'duration' => $duration,
                        'gallons' => round($duration * 34 / 60, 2)
                    ];
                }

                $finished = true;
                break;
            }
        }

        fclose($fp);
    }

    $payload = json_encode([
        'key' => $key,
        'checked' => time(),
        'result' => $result
    ]);

    $tmp = @tempnam(dirname($cache), 'cycle-');

    if ($tmp !== false) {
        if (@file_put_contents($tmp, $payload) !== false) {
            @rename($tmp, $cache);
        }
        if (file_exists($tmp)) {
            @unlink($tmp);
        }
    }

    return $result;
}

function readSumpStatus() {
    $sump = readSensor(
        'sump_info.txt',
        '/^(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}) water height: (-?\d+(?:\.\d+)?)" sump run time: (\d+(?:\.\d+)?)s sump cycles: (\d+)$/D',
        10
    );

    if ($sump['data']) {
        $m = $sump['data'];
        $sump['data'] = [
            'timestamp' => $m[1],
            'height' => (float)$m[2],
            'runtime' => (float)$m[3],
            'cycles' => $m[4]
        ];
    }
    return $sump;
}

if (($_SERVER['QUERY_STRING'] ?? '') === 'last_cycle=1') {
    header('Content-Type: application/json');
    header('Cache-Control: no-store, max-age=0');

    $sump = readSumpStatus();
    echo json_encode([
        'last_cycle' => lastPumpCycle($sump['data'])
    ], JSON_THROW_ON_ERROR);

    exit;
}

if (isset($_GET['data'])) {
    header('Content-Type: application/json');
    header('Cache-Control: no-store, max-age=0');

    $sump = readSumpStatus();

    $env = readSensor(
        'temp_humidity.txt',
        '/^(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}) temperature: (-?\d+(?:\.\d+)?)F humidity: (\d+(?:\.\d+)?)%$/D',
        180
    );

    if ($env['data']) {
        $m = $env['data'];
        $env['data'] = [
            'timestamp' => $m[1],
            'temperature' => (float)$m[2],
            'humidity' => (float)$m[3]
        ];

        if ($env['data']['humidity'] > 100) {
            $env['status'] = 'invalid';
        }
    }

    echo json_encode([
        'server_time' => date('Y-m-d H:i:s'),
        'sump' => $sump,
        'environment' => $env,
        'server_epoch' => time(),
        'last_cycle' => lastPumpCycle($sump['data'])
    ], JSON_THROW_ON_ERROR);

    exit;
}
?>
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="theme-color" content="#0b1120">
<title>SumpPi | Live Monitoring</title>

<style>
:root {
    color-scheme: dark;
    --bg: #0b1120;
    --panel: #131e30;
    --border: #26364c;
    --text: #f1f5f9;
    --muted: #94a3b8;
    --blue: #38bdf8;
    --green: #4ade80;
    --amber: #fbbf24;
    --red: #f87171;
}

* { box-sizing: border-box; }

body {
    margin: 0;
    background: var(--bg);
    color: var(--text);
    font-family: system-ui, -apple-system,
                 BlinkMacSystemFont, "Segoe UI", sans-serif;
    font-variant-numeric: tabular-nums;
}

main {
    max-width: 1000px;
    margin: auto;
    padding: 32px 22px;
}

header {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 16px;
    margin-bottom: 28px;
}

h1 {
    margin: 0;
    font-size: 32px;
    letter-spacing: -1.5px;
}

h1 span { color: var(--blue); }

.subtitle {
    color: var(--muted);
    font-size: 13px;
    margin-top: 5px;
}

.badge {
    border: 1px solid var(--border);
    border-radius: 20px;
    padding: 8px 14px;
    font-size: 12px;
    font-weight: 600;
    white-space: nowrap;
}

.good { color: var(--green); }
.warning { color: var(--amber); }
.danger { color: var(--red); }

.panel {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 16px;
    padding: 24px;
}

.hero {
    display: flex;
    align-items: center;
    gap: 36px;
    margin-bottom: 16px;
    min-height: 300px;
}

.tank {
    position: relative;
    width: 130px;
    height: 230px;
    flex-shrink: 0;
    background: #0b1424;
    border: 2px solid #52647b;
    border-top: 0;
    border-radius: 0 0 14px 14px;
    overflow: hidden;
}

.water {
    position: absolute;
    bottom: 0;
    width: 100%;
    height: 0;
    background: linear-gradient(
        180deg, #0ea5e9, #075985
    );
    border-top: 3px solid #7dd3fc;
    transition: height .8s ease;
}

.threshold {
    position: absolute;
    left: 0;
    right: 0;
    border-top: 1px dashed;
    font-size: 10px;
    text-align: right;
    padding: 3px 5px;
}

.critical {
    bottom: 85.714%;
    color: var(--red);
}

.high {
    bottom: 66.667%;
    color: var(--amber);
}

.tank-percent {
    position: absolute;
    bottom: 15px;
    width: 100%;
    text-align: center;
    font-size: 25px;
    font-weight: 700;
    text-shadow: 0 1px 5px #000;
}

.label {
    color: var(--muted);
    font-size: 11px;
    text-transform: uppercase;
    letter-spacing: 1.3px;
    font-weight: 600;
}

.big-value {
    font-size: clamp(38px, 7vw, 64px);
    font-weight: 650;
    letter-spacing: -2px;
    color: var(--blue);
    margin: 8px 0;
}

.status {
    font-size: 15px;
    font-weight: 600;
    margin: 10px 0;
}

.detail {
    color: var(--muted);
    font-size: 13px;
    line-height: 1.7;
}

.grid {
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    gap: 16px;
}

.metric {
    font-size: clamp(22px, 3.4vw, 32px);
    font-weight: 600;
    margin: 12px 0 5px;
    letter-spacing: -0.7px;
}

.section-title {
    font-size: 13px;
    color: var(--muted);
    letter-spacing: 1.2px;
    text-transform: uppercase;
    margin: 26px 0 12px;
}

.environment {
    grid-template-columns: repeat(2, 1fr);
}

footer {
    display: flex;
    justify-content: space-between;
    flex-wrap: wrap;
    gap: 8px;
    color: var(--muted);
    font-size: 11px;
    margin-top: 25px;
    line-height: 1.8;
}

.notice {
    color: var(--muted);
    font-size: 11px;
    margin-top: 18px;
}

@media (max-width: 600px) {
    main { padding: 20px 14px; }
    .panel { padding: 17px; }
    .hero { gap: 20px; min-height: 250px; }
    .tank { width: 94px; height: 190px; }
    .grid { grid-template-columns: repeat(2, 1fr); }
    .grid .panel:last-child:nth-child(3) {
        grid-column: span 2;
    }
    .big-value { font-size: 40px; }
    h1 { font-size: 27px; }
}
</style>
</head>

<body>
<main>

<header>
    <div>
        <h1>Sump<span>Pi</span></h1>
        <div class="subtitle">
            Home Sump Monitoring System
        </div>
    </div>
    <div id="connection" class="badge">
        Connecting...
    </div>
</header>

<div class="panel hero">
    <div class="tank">
        <div id="water" class="water"></div>
        <div class="threshold critical">18" critical</div>
        <div class="threshold high">14" high</div>
        <div id="percent" class="tank-percent">--</div>
    </div>

    <div>
        <div class="label">Current water level</div>
        <div id="height" class="big-value">--</div>
        <div id="water-status" class="status">
            Waiting for data
        </div>
        <div id="headroom" class="detail"></div>
        <div class="detail">Pit depth: 21 inches</div>
        <div id="sump-age" class="detail"></div>
    </div>
</div>

<div class="section-title">Pump statistics</div>

<div class="grid">
    <div class="panel">
        <div class="label">Lifetime cycles</div>
        <div id="cycles" class="metric">--</div>
        <div class="detail">Completed pump cycles</div>
    </div>

    <div class="panel">
        <div class="label">Total runtime</div>
        <div id="runtime" class="metric">--</div>
        <div class="detail">Lifetime operating hours</div>
    </div>

    <div class="panel">
        <div class="label">Average cycle</div>
        <div id="average" class="metric">--</div>
        <div class="detail">Seconds per pump cycle</div>
    </div>
</div>


<div class="panel" style="margin-top:16px">
    <div class="label">Last pump cycle</div>
    <div id="last-cycle-age" class="metric"
         style="color:var(--blue)">--</div>
    <div id="last-cycle-time" class="detail">
        Searching recent history...
    </div>
    <div style="display:flex;gap:36px;margin-top:20px;flex-wrap:wrap">
        <div>
            <div class="label">Cycle duration</div>
            <div id="last-cycle-duration" class="metric">--</div>
        </div>
        <div>
            <div class="label">Estimated water pumped</div>
            <div id="last-cycle-gallons" class="metric">--</div>
            <div class="detail">Based on 34 GPM</div>
        </div>
    </div>
</div>

<div class="section-title">Basement environment</div>

<div class="grid environment">
    <div class="panel">
        <div class="label">Temperature</div>
        <div id="temperature" class="metric">--</div>
        <div id="env-age" class="detail"></div>
    </div>

    <div class="panel">
        <div class="label">Relative humidity</div>
        <div id="humidity" class="metric">--</div>
        <div id="env-status" class="detail"></div>
    </div>
</div>

<div class="notice">
    Water-level indicators reflect the latest measurement,
    not confirmed alarm events. Remote notifications are
    not yet enabled.
</div>

<footer>
    <span id="updated">Waiting for update</span>
    <span>SumpPi &middot; Live monitoring &middot; 2026</span>
</footer>

</main>

<script>
const PIT_DEPTH = 21;
const HIGH_WATER = 14;
const CRITICAL_WATER = 18;
const SUSPECT_WATER = 32;

const el = id => document.getElementById(id);

function text(id, value) {
    el(id).textContent = value;
}

function status(id, value, style) {
    el(id).textContent = value;
    el(id).className = "status " + style;
}

function connection(value, style) {
    el("connection").textContent = value;
    el("connection").className = "badge " + style;
}

function ageText(sensor) {
    if (sensor.age === null)
        return sensor.status;

    return sensor.status === "ok"
        ? "Updated " + Math.max(0, sensor.age) + "s ago"
        : sensor.status + " (" + sensor.age + "s)";
}

function clearWater() {
    el("water").style.height = "0%";
    text("percent", "--");
    text("height", "--");
    text("headroom", "");
}


function renderLastCycle(cycle, now) {
    if (!cycle) {
        text("last-cycle-age", "--");
        text("last-cycle-time", "No confirmed recent cycle");
        text("last-cycle-duration", "--");
        text("last-cycle-gallons", "--");
        return;
    }

    const seconds = Math.max(0, now - cycle.epoch);
    const days = Math.floor(seconds / 86400);
    const hours = Math.floor(seconds / 3600) % 24;
    const minutes = Math.floor(seconds / 60) % 60;

    let elapsed;

    if (days > 0)
        elapsed = days + "d " + hours + "h ago";
    else if (hours > 0)
        elapsed = hours + "h " + minutes + "m ago";
    else if (minutes > 0)
        elapsed = minutes + " min ago";
    else
        elapsed = seconds + " sec ago";

    text("last-cycle-age", elapsed);
    text("last-cycle-time", "Completed: " + cycle.timestamp);
    text("last-cycle-duration", cycle.duration.toFixed(2) + " s");
    text("last-cycle-gallons", cycle.gallons.toFixed(2) + " gal");
}

function render(data) {
    renderLastCycle(data.last_cycle, data.server_epoch);
    const s = data.sump;
    const e = data.environment;

    connection(
        s.status === "ok" && e.status === "ok"
            ? "● Live data" : "● Degraded",
        s.status === "ok" && e.status === "ok"
            ? "good" : "warning"
    );

    text("sump-age", ageText(s));
    text("env-age", ageText(e));

    if (s.data) {
        const d = s.data;
        const h = d.height;

        text("cycles", BigInt(d.cycles).toLocaleString());
        text("runtime", (d.runtime / 3600).toFixed(2) + " h");

        text("average", Number(d.cycles) > 0
            ? (d.runtime / Number(d.cycles)).toFixed(2) + " s"
            : "--");

        if (s.status !== "ok") {
            clearWater();
            status("water-status", "Water data " + s.status,
                   "warning");
        } else if (h >= SUSPECT_WATER || h < 0) {
            clearWater();
            text("height", h.toFixed(2) + "″");
            status("water-status",
                   "Suspect sensor reading", "danger");
            text("headroom", "Verify actual water level");
            connection("● Check sensor", "warning");
        } else {
            const percent = Math.max(0,
                Math.min(100, h / PIT_DEPTH * 100));

            el("water").style.height = percent + "%";

            text("percent", Math.round(percent) + "%");
            text("height", h.toFixed(2) + "″");

            if (h >= CRITICAL_WATER) {
                status("water-status",
                       "● Critical reading", "danger");
                el("water").style.background =
                    "linear-gradient(#ef4444,#991b1b)";
            } else if (h >= HIGH_WATER) {
                status("water-status",
                       "● High-water reading", "warning");
                el("water").style.background =
                    "linear-gradient(#f59e0b,#92400e)";
            } else {
                status("water-status",
                       "● Normal reading", "good");
                el("water").style.background =
                    "linear-gradient(#0ea5e9,#075985)";
            }

            const margin = HIGH_WATER - h;

            text("headroom",
                Math.abs(margin).toFixed(2) +
                (margin >= 0
                    ? "″ below high-water threshold"
                    : "″ above high-water threshold"));
        }
    } else {
        clearWater();
        status("water-status", "Water data unavailable",
               "warning");
        text("cycles", "--");
        text("runtime", "--");
        text("average", "--");
    }

    if (e.data && e.status === "ok") {
        text("temperature",
             e.data.temperature.toFixed(2) + "°F");
        text("humidity",
             e.data.humidity.toFixed(1) + "%");
        text("env-status", "Sensor healthy");
        el("env-status").className = "detail good";
    } else {
        text("temperature", "--");
        text("humidity", "--");
        text("env-status", "Sensor " + e.status);
        el("env-status").className = "detail warning";
    }

    text("updated", "Server time: " + data.server_time);
}

async function update() {
    try {
        const response = await fetch("?data=1", {
            cache: "no-store",
            signal: AbortSignal.timeout(5000)
        });

        if (!response.ok)
            throw new Error("HTTP error");

        render(await response.json());

    } catch (error) {
        connection("● Connection lost", "danger");
        clearWater();
        status("water-status", "Live data unavailable",
               "warning");
        text("sump-age", "Connection unavailable");
        text("env-age", "Connection unavailable");
        text("env-status", "Connection unavailable");
        text("temperature", "--");
        text("humidity", "--");
        text("cycles", "--");
        text("runtime", "--");
        text("average", "--");
        renderLastCycle(null, 0);
        text("last-cycle-time", "Connection unavailable");
        text("updated", "Waiting to reconnect");
    } finally {
        setTimeout(update, 2000);
    }
}

update();
</script>

</body>
</html>
