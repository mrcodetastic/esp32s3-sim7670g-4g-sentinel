<?php
/**
 * ESP32-S3 SIM7670G 4G Tracker — Single-File Trip & Telemetry Ingest Endpoint
 *
 * - Stores trips and incremental MPU-6050 + GNSS + Battery points in SQLite (PDO).
 * - POST JSON from ESP32-S3: {"device_id":"...", "records":[ ... ]}
 * - GET  in browser:         Lightweight Trip Dashboard (HTML)
 * - GET  ?format=json:       List recent trips as JSON (add &trip_id=... for full points)
 * - GET  ?format=gpx&trip_id=... : Download trip as a standard GPX track
 *
 * Requirements: PHP 8.0+ with pdo_sqlite enabled (standard on virtually all PHP hosts).
 */

declare(strict_types=1);

/* ===================== Configuration ===================== */
const INGEST_ENABLED = true;                 // Set to false to disable POST ingestion (returns HTTP 503)
const API_KEY = '';                          // Set a secret string to require X-API-Key on POST (empty = open)
const DASHBOARD_USER = '';                   // Set username + password below to protect Dashboard/JSON/GPX/Delete
const DASHBOARD_PASS = '';                   // (Leaves ESP32 POST telemetry ingestion unaffected)
const DB_PATH = __DIR__ . '/trips.sqlite';   // SQLite database file (auto-created)
const MAX_BODY_BYTES = 524288;               // 512 KB max POST payload
/* ========================================================= */

function jsonResponse(int $code, array $payload): never
{
    http_response_code($code);
    header('Content-Type: application/json; charset=utf-8');
    echo json_encode($payload, JSON_UNESCAPED_SLASHES | JSON_PRETTY_PRINT);
    exit;
}

function getRequestHeader(string $name): string
{
    $key = 'HTTP_' . strtoupper(str_replace('-', '_', $name));
    if (!empty($_SERVER[$key])) {
        return trim((string)$_SERVER[$key]);
    }
    if (function_exists('getallheaders')) {
        foreach (getallheaders() as $k => $v) {
            if (strcasecmp($k, $name) === 0) {
                return trim((string)$v);
            }
        }
    }
    return '';
}

function initDatabase(): PDO
{
    $pdo = new PDO('sqlite:' . DB_PATH, null, null, [
        PDO::ATTR_ERRMODE            => PDO::ERRMODE_EXCEPTION,
        PDO::ATTR_DEFAULT_FETCH_MODE => PDO::FETCH_ASSOC,
    ]);
    $pdo->exec('PRAGMA journal_mode = WAL;');
    $pdo->exec('PRAGMA synchronous = NORMAL;');
    $pdo->exec('PRAGMA foreign_keys = ON;');

    $pdo->exec(<<<'SQL'
        CREATE TABLE IF NOT EXISTS trips (
            trip_id        TEXT PRIMARY KEY,
            device_id      TEXT NOT NULL,
            status         TEXT NOT NULL DEFAULT 'active',
            started_at     TEXT NOT NULL,
            ended_at       TEXT,
            duration_sec   INTEGER NOT NULL DEFAULT 0,
            distance_km    REAL NOT NULL DEFAULT 0,
            max_speed_kmh  REAL NOT NULL DEFAULT 0,
            peak_g         REAL NOT NULL DEFAULT 0,
            max_pitch_deg  REAL NOT NULL DEFAULT 0,
            max_roll_deg   REAL NOT NULL DEFAULT 0,
            start_lat      REAL,
            start_lon      REAL,
            end_lat        REAL,
            end_lon        REAL,
            point_count    INTEGER NOT NULL DEFAULT 0,
            end_reason     TEXT,
            updated_at     TEXT NOT NULL
        );

        CREATE INDEX IF NOT EXISTS idx_trips_device_started ON trips(device_id, started_at DESC);

        CREATE TABLE IF NOT EXISTS telemetry_points (
            id             INTEGER PRIMARY KEY AUTOINCREMENT,
            trip_id        TEXT NOT NULL,
            device_id      TEXT NOT NULL,
            seq            INTEGER NOT NULL,
            event          TEXT NOT NULL,
            recorded_at    TEXT NOT NULL,
            uptime_ms      INTEGER NOT NULL DEFAULT 0,
            gps_valid      INTEGER NOT NULL DEFAULT 0,
            lat            REAL NOT NULL DEFAULT 0,
            lon            REAL NOT NULL DEFAULT 0,
            alt_m          REAL NOT NULL DEFAULT 0,
            speed_kmh      REAL NOT NULL DEFAULT 0,
            course_deg     REAL NOT NULL DEFAULT 0,
            mpu_samples    INTEGER NOT NULL DEFAULT 0,
            peak_g         REAL NOT NULL DEFAULT 0,
            avg_g          REAL NOT NULL DEFAULT 0,
            max_lin_ax     REAL NOT NULL DEFAULT 0,
            max_lin_ay     REAL NOT NULL DEFAULT 0,
            max_lin_az     REAL NOT NULL DEFAULT 0,
            raw_ax         REAL NOT NULL DEFAULT 0,
            raw_ay         REAL NOT NULL DEFAULT 0,
            raw_az         REAL NOT NULL DEFAULT 0,
            pitch_deg      REAL NOT NULL DEFAULT 0,
            roll_deg       REAL NOT NULL DEFAULT 0,
            temp_c         REAL NOT NULL DEFAULT 0,
            bat_v          REAL NOT NULL DEFAULT 0,
            bat_pct        REAL NOT NULL DEFAULT 0,
            received_at    TEXT NOT NULL,
            UNIQUE(device_id, trip_id, seq)
        );

        CREATE INDEX IF NOT EXISTS idx_points_trip_seq ON telemetry_points(trip_id, seq);
    SQL);

    return $pdo;
}

try {
    $pdo = initDatabase();
} catch (Throwable $e) {
    jsonResponse(500, ['ok' => false, 'error' => 'Database init failed: ' . $e->getMessage()]);
}

$method = strtoupper($_SERVER['REQUEST_METHOD'] ?? 'GET');
$isTelemetryPost = ($method === 'POST' && ($_POST['action'] ?? '') !== 'delete');

/* Optional Basic Auth for Dashboard / JSON / GPX / Delete (never blocks ESP32 telemetry POST) */
if (!$isTelemetryPost && DASHBOARD_USER !== '' && DASHBOARD_PASS !== '') {
    $u = (string)($_SERVER['PHP_AUTH_USER'] ?? '');
    $p = (string)($_SERVER['PHP_AUTH_PW'] ?? '');
    if ($u === '' && !empty($_SERVER['HTTP_AUTHORIZATION']) && stripos($_SERVER['HTTP_AUTHORIZATION'], 'Basic ') === 0) {
        $decoded = base64_decode(substr($_SERVER['HTTP_AUTHORIZATION'], 6), true);
        if ($decoded !== false && str_contains($decoded, ':')) {
            [$u, $p] = explode(':', $decoded, 2);
        }
    }
    if (!hash_equals(DASHBOARD_USER, $u) || !hash_equals(DASHBOARD_PASS, $p)) {
        header('WWW-Authenticate: Basic realm="ESP32-S3 Tracker Dashboard"');
        http_response_code(401);
        echo 'Unauthorized';
        exit;
    }
}

/* ===================== POST: Delete Trip from UI ===================== */
if ($method === 'POST' && ($_POST['action'] ?? '') === 'delete') {
    $delTripId = trim((string)($_POST['trip_id'] ?? ''));
    if ($delTripId !== '') {
        try {
            $pdo->beginTransaction();
            $d1 = $pdo->prepare('DELETE FROM telemetry_points WHERE trip_id = :id');
            $d1->execute([':id' => $delTripId]);
            $d2 = $pdo->prepare('DELETE FROM trips WHERE trip_id = :id');
            $d2->execute([':id' => $delTripId]);
            $pdo->commit();
        } catch (Throwable $e) {
            if ($pdo->inTransaction()) {
                $pdo->rollBack();
            }
            jsonResponse(500, ['ok' => false, 'error' => 'Delete failed: ' . $e->getMessage()]);
        }
    }
    $redirect = strtok($_SERVER['REQUEST_URI'] ?? 'ingest.php', '?') ?: 'ingest.php';
    header('Location: ' . $redirect, true, 303);
    exit;
}

/* ===================== POST: Ingest Batched Telemetry ===================== */
if ($method === 'POST') {
    if (!INGEST_ENABLED) {
        jsonResponse(503, ['ok' => false, 'error' => 'Ingest endpoint is disabled (INGEST_ENABLED = false)']);
    }

    if (API_KEY !== '') {
        $provided = getRequestHeader('X-API-Key');
        if ($provided === '' || !hash_equals(API_KEY, $provided)) {
            jsonResponse(401, ['ok' => false, 'error' => 'Unauthorized: invalid X-API-Key']);
        }
    }

    $raw = file_get_contents('php://input', false, null, 0, MAX_BODY_BYTES + 1);
    if ($raw === false || $raw === '') {
        jsonResponse(400, ['ok' => false, 'error' => 'Empty request body']);
    }
    if (strlen($raw) > MAX_BODY_BYTES) {
        jsonResponse(413, ['ok' => false, 'error' => 'Payload too large']);
    }

    $data = json_decode($raw, true);
    if (!is_array($data)) {
        jsonResponse(400, ['ok' => false, 'error' => 'Invalid JSON']);
    }

    $deviceId = trim((string)($data['device_id'] ?? 'unknown'));
    if ($deviceId === '') {
        $deviceId = 'unknown';
    }

    $records = [];
    if (isset($data['records']) && is_array($data['records'])) {
        $records = $data['records'];
    } elseif (isset($data['trip_id'])) {
        $records = [$data];
    } else {
        jsonResponse(400, ['ok' => false, 'error' => 'Missing records array']);
    }

    $nowUtc = gmdate('Y-m-d\TH:i:s\Z');
    $inserted = 0;
    $tripsTouched = [];

    $insertPoint = $pdo->prepare(<<<'SQL'
        INSERT OR IGNORE INTO telemetry_points (
            trip_id, device_id, seq, event, recorded_at, uptime_ms,
            gps_valid, lat, lon, alt_m, speed_kmh, course_deg,
            mpu_samples, peak_g, avg_g,
            max_lin_ax, max_lin_ay, max_lin_az,
            raw_ax, raw_ay, raw_az,
            pitch_deg, roll_deg, temp_c,
            bat_v, bat_pct, received_at
        ) VALUES (
            :trip_id, :device_id, :seq, :event, :recorded_at, :uptime_ms,
            :gps_valid, :lat, :lon, :alt_m, :speed_kmh, :course_deg,
            :mpu_samples, :peak_g, :avg_g,
            :max_lin_ax, :max_lin_ay, :max_lin_az,
            :raw_ax, :raw_ay, :raw_az,
            :pitch_deg, :roll_deg, :temp_c,
            :bat_v, :bat_pct, :received_at
        )
    SQL);

    $upsertTrip = $pdo->prepare(<<<'SQL'
        INSERT INTO trips (
            trip_id, device_id, status, started_at, ended_at,
            duration_sec, distance_km, max_speed_kmh, peak_g,
            max_pitch_deg, max_roll_deg,
            start_lat, start_lon, end_lat, end_lon,
            point_count, end_reason, updated_at
        ) VALUES (
            :trip_id, :device_id, :status, :started_at, :ended_at,
            :duration_sec, :distance_km, :max_speed_kmh, :peak_g,
            :max_pitch_deg, :max_roll_deg,
            :start_lat, :start_lon, :end_lat, :end_lon,
            :point_count, :end_reason, :updated_at
        )
        ON CONFLICT(trip_id) DO UPDATE SET
            status        = CASE WHEN excluded.status = 'completed' THEN 'completed' ELSE trips.status END,
            ended_at      = COALESCE(excluded.ended_at, trips.ended_at),
            duration_sec  = MAX(trips.duration_sec, excluded.duration_sec),
            distance_km   = MAX(trips.distance_km, excluded.distance_km),
            max_speed_kmh = MAX(trips.max_speed_kmh, excluded.max_speed_kmh),
            peak_g        = MAX(trips.peak_g, excluded.peak_g),
            max_pitch_deg = CASE WHEN ABS(excluded.max_pitch_deg) > ABS(trips.max_pitch_deg) THEN excluded.max_pitch_deg ELSE trips.max_pitch_deg END,
            max_roll_deg  = CASE WHEN ABS(excluded.max_roll_deg)  > ABS(trips.max_roll_deg)  THEN excluded.max_roll_deg  ELSE trips.max_roll_deg  END,
            start_lat     = COALESCE(trips.start_lat, excluded.start_lat),
            start_lon     = COALESCE(trips.start_lon, excluded.start_lon),
            end_lat       = COALESCE(excluded.end_lat, trips.end_lat),
            end_lon       = COALESCE(excluded.end_lon, trips.end_lon),
            point_count   = MAX(trips.point_count, excluded.point_count),
            end_reason    = COALESCE(excluded.end_reason, trips.end_reason),
            updated_at    = excluded.updated_at
    SQL);

    try {
        $pdo->beginTransaction();

        foreach ($records as $rec) {
            if (!is_array($rec) || empty($rec['trip_id'])) {
                continue;
            }
            $tripId = (string)$rec['trip_id'];
            $event  = (string)($rec['event'] ?? 'point');
            $seq    = (int)($rec['seq'] ?? 0);
            $recAt  = trim((string)($rec['recorded_at'] ?? ''));
            if ($recAt === '') {
                $recAt = $nowUtc;
            }

            $gps = is_array($rec['gps'] ?? null) ? $rec['gps'] : [];
            $mpu = is_array($rec['mpu'] ?? null) ? $rec['mpu'] : [];
            $bat = is_array($rec['battery'] ?? null) ? $rec['battery'] : [];
            $trp = is_array($rec['trip'] ?? null) ? $rec['trip'] : [];

            $gpsValid = !empty($gps['valid']) ? 1 : 0;

            $insertPoint->execute([
                ':trip_id'     => $tripId,
                ':device_id'   => $deviceId,
                ':seq'         => $seq,
                ':event'       => $event,
                ':recorded_at' => $recAt,
                ':uptime_ms'   => (int)($rec['uptime_ms'] ?? 0),
                ':gps_valid'   => $gpsValid,
                ':lat'         => (float)($gps['lat'] ?? 0.0),
                ':lon'         => (float)($gps['lon'] ?? 0.0),
                ':alt_m'       => (float)($gps['alt_m'] ?? 0.0),
                ':speed_kmh'   => (float)($gps['speed_kmh'] ?? 0.0),
                ':course_deg'  => (float)($gps['course_deg'] ?? 0.0),
                ':mpu_samples' => (int)($mpu['samples'] ?? 0),
                ':peak_g'      => (float)($mpu['peak_g'] ?? 0.0),
                ':avg_g'       => (float)($mpu['avg_g'] ?? 0.0),
                ':max_lin_ax'  => (float)($mpu['max_lin_ax'] ?? 0.0),
                ':max_lin_ay'  => (float)($mpu['max_lin_ay'] ?? 0.0),
                ':max_lin_az'  => (float)($mpu['max_lin_az'] ?? 0.0),
                ':raw_ax'      => (float)($mpu['raw_ax'] ?? 0.0),
                ':raw_ay'      => (float)($mpu['raw_ay'] ?? 0.0),
                ':raw_az'      => (float)($mpu['raw_az'] ?? 0.0),
                ':pitch_deg'   => (float)($mpu['pitch_deg'] ?? 0.0),
                ':roll_deg'    => (float)($mpu['roll_deg'] ?? 0.0),
                ':temp_c'      => (float)($mpu['temp_c'] ?? 0.0),
                ':bat_v'       => (float)($bat['voltage_v'] ?? 0.0),
                ':bat_pct'     => (float)($bat['soc_pct'] ?? 0.0),
                ':received_at' => $nowUtc,
            ]);
            $inserted += $insertPoint->rowCount();

            $status   = ($event === 'trip_end' || ($trp['status'] ?? '') === 'completed') ? 'completed' : 'active';
            $endedAt  = ($status === 'completed') ? $recAt : null;
            $startLat = isset($trp['start_lat']) ? (float)$trp['start_lat'] : ($gpsValid ? (float)$gps['lat'] : null);
            $startLon = isset($trp['start_lon']) ? (float)$trp['start_lon'] : ($gpsValid ? (float)$gps['lon'] : null);
            $endLat   = isset($trp['end_lat'])   ? (float)$trp['end_lat']   : ($gpsValid ? (float)$gps['lat'] : null);
            $endLon   = isset($trp['end_lon'])   ? (float)$trp['end_lon']   : ($gpsValid ? (float)$gps['lon'] : null);

            $upsertTrip->execute([
                ':trip_id'       => $tripId,
                ':device_id'     => $deviceId,
                ':status'        => $status,
                ':started_at'    => $recAt,
                ':ended_at'      => $endedAt,
                ':duration_sec'  => (int)($trp['duration_sec'] ?? 0),
                ':distance_km'   => (float)($trp['distance_km'] ?? 0.0),
                ':max_speed_kmh' => (float)($trp['max_speed_kmh'] ?? ($gps['speed_kmh'] ?? 0.0)),
                ':peak_g'        => (float)($trp['peak_g'] ?? ($mpu['peak_g'] ?? 0.0)),
                ':max_pitch_deg' => (float)($trp['max_pitch_deg'] ?? ($mpu['pitch_deg'] ?? 0.0)),
                ':max_roll_deg'  => (float)($trp['max_roll_deg'] ?? ($mpu['roll_deg'] ?? 0.0)),
                ':start_lat'     => $startLat,
                ':start_lon'     => $startLon,
                ':end_lat'       => $endLat,
                ':end_lon'       => $endLon,
                ':point_count'   => (int)($trp['point_count'] ?? 1),
                ':end_reason'    => isset($trp['end_reason']) ? (string)$trp['end_reason'] : null,
                ':updated_at'    => $nowUtc,
            ]);

            $tripsTouched[$tripId] = true;
        }

        $pdo->commit();
    } catch (Throwable $e) {
        if ($pdo->inTransaction()) {
            $pdo->rollBack();
        }
        jsonResponse(500, ['ok' => false, 'error' => 'Ingest error: ' . $e->getMessage()]);
    }

    jsonResponse(200, [
        'ok'            => true,
        'inserted'      => $inserted,
        'trips_updated' => count($tripsTouched),
        'server_utc'    => $nowUtc,
    ]);
}

/* ===================== GET: JSON / GPX / HTML Dashboard ===================== */
$format = strtolower((string)($_GET['format'] ?? 'html'));
$tripId = trim((string)($_GET['trip_id'] ?? ''));

if ($format === 'json') {
    if ($tripId !== '') {
        $stmt = $pdo->prepare('SELECT * FROM trips WHERE trip_id = :id');
        $stmt->execute([':id' => $tripId]);
        $trip = $stmt->fetch();
        if (!$trip) {
            jsonResponse(404, ['ok' => false, 'error' => 'Trip not found']);
        }
        $pStmt = $pdo->prepare('SELECT * FROM telemetry_points WHERE trip_id = :id ORDER BY seq ASC');
        $pStmt->execute([':id' => $tripId]);
        jsonResponse(200, ['ok' => true, 'trip' => $trip, 'points' => $pStmt->fetchAll()]);
    }
    $trips = $pdo->query('SELECT * FROM trips ORDER BY updated_at DESC LIMIT 100')->fetchAll();
    jsonResponse(200, ['ok' => true, 'count' => count($trips), 'trips' => $trips]);
}

if ($format === 'gpx' && $tripId !== '') {
    $pStmt = $pdo->prepare('SELECT * FROM telemetry_points WHERE trip_id = :id AND gps_valid = 1 ORDER BY seq ASC');
    $pStmt->execute([':id' => $tripId]);
    $pts = $pStmt->fetchAll();

    header('Content-Type: application/gpx+xml; charset=utf-8');
    header('Content-Disposition: attachment; filename="' . preg_replace('/[^A-Za-z0-9._-]/', '_', $tripId) . '.gpx"');
    echo "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    echo "<gpx version=\"1.1\" creator=\"ESP32-S3-SIM7670G-4G-Tracker\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n";
    echo "  <trk><name>" . htmlspecialchars($tripId, ENT_XML1) . "</name><trkseg>\n";
    foreach ($pts as $p) {
        printf(
            "    <trkpt lat=\"%.6f\" lon=\"%.6f\"><ele>%.1f</ele><time>%s</time></trkpt>\n",
            (float)$p['lat'],
            (float)$p['lon'],
            (float)$p['alt_m'],
            htmlspecialchars((string)$p['recorded_at'], ENT_XML1)
        );
    }
    echo "  </trkseg></trk>\n</gpx>\n";
    exit;
}

/* Default GET: Clean HTML summary table */
$trips = $pdo->query('SELECT * FROM trips ORDER BY updated_at DESC LIMIT 100')->fetchAll();
$totalPoints = (int)$pdo->query('SELECT COUNT(*) FROM telemetry_points')->fetchColumn();
header('Content-Type: text/html; charset=utf-8');
?>
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32-S3 4G Tracker — Trip Logger</title>
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css" crossorigin="">
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js" crossorigin=""></script>
<style>
  body { font-family: system-ui, -apple-system, sans-serif; background: #0f172a; color: #e2e8f0; margin: 0; padding: 24px; }
  h1 { margin: 0 0 6px; font-size: 1.4rem; }
  .sub { color: #94a3b8; font-size: 0.9rem; margin-bottom: 20px; }
  .card { background: #1e293b; border: 1px solid #334155; border-radius: 10px; padding: 16px; overflow-x: auto; }
  table { width: 100%; border-collapse: collapse; font-size: 0.9rem; }
  th, td { text-align: left; padding: 10px 12px; border-bottom: 1px solid #334155; white-space: nowrap; }
  th { color: #94a3b8; font-weight: 600; font-size: 0.8rem; text-transform: uppercase; }
  .badge { padding: 3px 8px; border-radius: 999px; font-size: 0.75rem; font-weight: 600; }
  .active { background: #064e3b; color: #34d399; }
  .completed { background: #1e3a8a; color: #93c5fd; }
  a { color: #38bdf8; text-decoration: none; }
  a:hover { text-decoration: underline; }
  .btn-map { background: #0369a1; color: #e0f2fe; border: 1px solid #0284c7; border-radius: 5px; padding: 3px 8px; font-size: 0.78rem; cursor: pointer; }
  .btn-map:hover { background: #0284c7; }
  .btn-del { background: #7f1d1d; color: #fecaca; border: 1px solid #991b1b; border-radius: 5px; padding: 3px 8px; font-size: 0.78rem; cursor: pointer; }
  .btn-del:hover { background: #991b1b; }
  .modal-backdrop { display: none; position: fixed; inset: 0; background: rgba(2, 6, 23, 0.82); z-index: 1000; align-items: center; justify-content: center; padding: 16px; }
  .modal-backdrop.open { display: flex; }
  .modal-box { background: #1e293b; border: 1px solid #334155; border-radius: 12px; width: min(1100px, 96vw); height: min(760px, 90vh); display: flex; flex-direction: column; overflow: hidden; }
  .modal-hdr { display: flex; align-items: center; justify-content: space-between; gap: 12px; padding: 12px 16px; border-bottom: 1px solid #334155; }
  .modal-title { font-weight: 600; font-size: 1rem; font-family: monospace; }
  .modal-meta { color: #94a3b8; font-size: 0.82rem; margin-left: auto; }
  .btn-close { background: #334155; color: #e2e8f0; border: none; border-radius: 6px; padding: 5px 12px; cursor: pointer; font-size: 0.85rem; }
  .btn-close:hover { background: #475569; }
  #tripMap { flex: 1; width: 100%; background: #0f172a; }
</style>
</head>
<body>
  <h1>ESP32-S3 4G Vehicle Trip Logger</h1>
  <div class="sub">
    Ingest: <span class="badge <?= INGEST_ENABLED ? 'active' : 'completed' ?>"><?= INGEST_ENABLED ? 'ENABLED' : 'DISABLED' ?></span> &middot;
    Trips stored: <strong><?= count($trips) ?></strong> &middot;
    Total telemetry points: <strong><?= number_format($totalPoints) ?></strong> &middot;
    <a href="?format=json">All Trips JSON</a>
  </div>
  <div class="card">
    <table>
      <thead>
        <tr>
          <th>Trip ID</th>
          <th>Device</th>
          <th>Status</th>
          <th>Started (UTC)</th>
          <th>Duration</th>
          <th>Distance</th>
          <th>Max Speed</th>
          <th>Peak G</th>
          <th>Points</th>
          <th>Export</th>
        </tr>
      </thead>
      <tbody>
        <?php if (empty($trips)): ?>
          <tr><td colspan="10" style="color:#94a3b8;">No trips logged yet. Configure this URL in the ESP32 Web UI under <strong>Trip Logger</strong>.</td></tr>
        <?php else: foreach ($trips as $t): ?>
          <tr>
            <td style="font-family:monospace;"><?= htmlspecialchars((string)$t['trip_id']) ?></td>
            <td><?= htmlspecialchars((string)$t['device_id']) ?></td>
            <td><span class="badge <?= htmlspecialchars((string)$t['status']) ?>"><?= strtoupper(htmlspecialchars((string)$t['status'])) ?></span></td>
            <td><?= htmlspecialchars((string)$t['started_at']) ?></td>
            <td><?= gmdate('H:i:s', (int)$t['duration_sec']) ?></td>
            <td><?= number_format((float)$t['distance_km'], 2) ?> km</td>
            <td><?= number_format((float)$t['max_speed_kmh'], 1) ?> km/h</td>
            <td><?= number_format((float)$t['peak_g'], 2) ?> g</td>
            <td><?= (int)$t['point_count'] ?></td>
            <td>
              <button type="button" class="btn-map" onclick="openTripMap('<?= htmlspecialchars((string)$t['trip_id'], ENT_QUOTES) ?>')">View on Map</button> &middot;
              <a href="?format=json&amp;trip_id=<?= urlencode((string)$t['trip_id']) ?>">JSON</a> &middot;
              <a href="?format=gpx&amp;trip_id=<?= urlencode((string)$t['trip_id']) ?>">GPX</a> &middot;
              <form method="post" style="display:inline;" onsubmit="return confirm('Delete trip <?= htmlspecialchars((string)$t['trip_id'], ENT_QUOTES) ?> and all its telemetry points?');">
                <input type="hidden" name="action" value="delete">
                <input type="hidden" name="trip_id" value="<?= htmlspecialchars((string)$t['trip_id'], ENT_QUOTES) ?>">
                <button type="submit" class="btn-del">Delete</button>
              </form>
            </td>
          </tr>
        <?php endforeach; endif; ?>
      </tbody>
    </table>
  </div>
  <div id="mapModal" class="modal-backdrop" onclick="if(event.target===this)closeTripMap()">
    <div class="modal-box">
      <div class="modal-hdr">
        <span id="mapTitle" class="modal-title">Trip Map</span>
        <span id="mapMeta" class="modal-meta">Loading...</span>
        <button type="button" class="btn-close" onclick="closeTripMap()">Close</button>
      </div>
      <div id="tripMap"></div>
    </div>
  </div>

  <script>
  let tripMap = null;
  let tripLayerGroup = null;
  let tripPolyline = null;
  let activePoints = [];

  function ensureMap() {
    if (tripMap) return;
    tripMap = L.map('tripMap');
    L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
      maxZoom: 19,
      attribution: '&copy; OpenStreetMap contributors'
    }).addTo(tripMap);
    tripLayerGroup = L.layerGroup().addTo(tripMap);
    tripMap.on('zoomend', renderSimplifiedTrack);
  }

  function simplifyForCurrentZoom(points, minPx) {
    if (!tripMap || points.length <= 2) return points;
    const minDistSq = minPx * minPx;
    const kept = [points[0]];
    let lastPt = tripMap.latLngToLayerPoint([points[0].lat, points[0].lon]);
    for (let i = 1; i < points.length - 1; i++) {
      const p = tripMap.latLngToLayerPoint([points[i].lat, points[i].lon]);
      const dx = p.x - lastPt.x;
      const dy = p.y - lastPt.y;
      if ((dx * dx + dy * dy) >= minDistSq) {
        kept.push(points[i]);
        lastPt = p;
      }
    }
    kept.push(points[points.length - 1]);
    return kept;
  }

  function renderSimplifiedTrack() {
    if (!tripMap || !activePoints.length) return;
    const zoom = tripMap.getZoom();
    // Use 4px screen-space threshold so thousands of points collapse cleanly when zoomed out
    const simplified = simplifyForCurrentZoom(activePoints, 4);
    const latlngs = simplified.map(p => [p.lat, p.lon]);
    if (tripPolyline) {
      tripPolyline.setLatLngs(latlngs);
    } else {
      tripPolyline = L.polyline(latlngs, { color: '#38bdf8', weight: 4, opacity: 0.9 }).addTo(tripLayerGroup);
    }
    document.getElementById('mapMeta').textContent =
      `Showing ${simplified.length.toLocaleString()} / ${activePoints.length.toLocaleString()} GPS points (zoom ${zoom})`;
  }

  async function openTripMap(tripId) {
    const modal = document.getElementById('mapModal');
    document.getElementById('mapTitle').textContent = tripId;
    document.getElementById('mapMeta').textContent = 'Loading GPS points...';
    modal.classList.add('open');

    ensureMap();
    tripLayerGroup.clearLayers();
    tripPolyline = null;
    activePoints = [];

    setTimeout(() => tripMap.invalidateSize(), 50);

    try {
      const res = await fetch(`?format=json&trip_id=${encodeURIComponent(tripId)}`);
      const data = await res.json();
      if (!data.ok || !Array.isArray(data.points)) {
        document.getElementById('mapMeta').textContent = 'Failed to load trip points';
        return;
      }
      activePoints = data.points.filter(p => Number(p.gps_valid) === 1 && (Number(p.lat) !== 0 || Number(p.lon) !== 0));
      if (!activePoints.length) {
        document.getElementById('mapMeta').textContent = 'No valid GPS fix points in this trip';
        tripMap.setView([0, 0], 2);
        return;
      }

      const start = activePoints[0];
      const end = activePoints[activePoints.length - 1];
      L.circleMarker([start.lat, start.lon], { radius: 7, color: '#10b981', fillColor: '#34d399', fillOpacity: 1 })
        .bindPopup(`<b>Start</b><br>${start.recorded_at}<br>Speed: ${Number(start.speed_kmh).toFixed(1)} km/h`)
        .addTo(tripLayerGroup);
      L.circleMarker([end.lat, end.lon], { radius: 7, color: '#ef4444', fillColor: '#f87171', fillOpacity: 1 })
        .bindPopup(`<b>End</b><br>${end.recorded_at}<br>Speed: ${Number(end.speed_kmh).toFixed(1)} km/h`)
        .addTo(tripLayerGroup);

      const bounds = L.latLngBounds(activePoints.map(p => [p.lat, p.lon]));
      tripMap.fitBounds(bounds, { padding: [30, 30], maxZoom: 17 });
      renderSimplifiedTrack();
    } catch (e) {
      document.getElementById('mapMeta').textContent = 'Error loading trip data';
    }
  }

  function closeTripMap() {
    document.getElementById('mapModal').classList.remove('open');
  }
  </script>
</body>
</html>
