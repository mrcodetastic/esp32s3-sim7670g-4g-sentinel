(() => {
  const AUTH_KEY = 'gw_auth';
  let authHeader = null;
  try {
    authHeader = sessionStorage.getItem(AUTH_KEY);
  } catch (_) {}
  if (!authHeader) {
    window.location.replace('/login.html');
    return;
  }

  let currentPage = 'overview';
  let pollTimer = null;
  let map = null;
  let currentMarker = null;
  let trackPolyline = null;
  let historyMarkers = [];

  const PAGE_TITLES = {
    overview: 'System Overview',
    network: 'Network Statistics',
    modem: 'Modem Administration (UART1)',
    sms: 'SMS Messages',
    imu: 'IMU / Motion Live Feed',
    location: 'Location & GNSS History',
    trip: 'Trip Logger & Cloud Endpoint',
    sleeptest: 'Deep Sleep & Wake-Up Test',
    logs: 'Serial Output Logs',
    settings: 'General Settings',
  };

  /* -------------------- Helpers -------------------- */
  function showToast(msg, isErr = false) {
    const el = document.getElementById('toast');
    el.textContent = msg;
    el.style.borderColor = isErr ? 'var(--err)' : 'var(--accent)';
    el.style.display = 'block';
    clearTimeout(el._t);
    el._t = setTimeout(() => { el.style.display = 'none'; }, 3500);
  }

  function fmtUptime(sec) {
    sec = Math.max(0, Math.floor(sec || 0));
    const d = Math.floor(sec / 86400);
    const h = Math.floor((sec % 86400) / 3600);
    const m = Math.floor((sec % 3600) / 60);
    const s = sec % 60;
    if (d > 0) return `${d}d ${h}h ${m}m`;
    if (h > 0) return `${h}h ${m}m ${s}s`;
    return `${m}m ${s}s`;
  }

  function fmtBytes(b) {
    if (!b || b < 0) return '0 B';
    const units = ['B', 'KB', 'MB', 'GB'];
    let i = 0;
    let v = b;
    while (v >= 1024 && i < units.length - 1) { v /= 1024; i++; }
    return `${v.toFixed(i === 0 ? 0 : 1)} ${units[i]}`;
  }

  function setBadge(el, text, cls) {
    el.textContent = text;
    el.className = 'badge ' + cls;
  }

  function pppBadgeClass(state) {
    if (state === 'connected') return 'badge-ok';
    if (state === 'connecting' || state === 'reconnecting') return 'badge-warn';
    return 'badge-err';
  }

  async function api(path, opts = {}) {
    const headers = Object.assign({ Authorization: authHeader }, opts.headers || {});
    if (opts.body && typeof opts.body === 'object') {
      headers['Content-Type'] = 'application/json';
      opts.body = JSON.stringify(opts.body);
    }
    const res = await fetch(path, Object.assign({}, opts, { headers }));
    if (res.status === 401) {
      sessionStorage.removeItem(AUTH_KEY);
      window.location.href = '/login.html';
      throw new Error('Unauthorized');
    }
    return res.json();
  }

  /* -------------------- Navigation -------------------- */
  function switchPage(page) {
    currentPage = page;
    document.querySelectorAll('.page').forEach(p => p.classList.remove('active'));
    document.getElementById('page-' + page).classList.add('active');
    document.querySelectorAll('.nav button').forEach(b => {
      b.classList.toggle('active', b.dataset.page === page);
    });
    document.getElementById('page-title').textContent = PAGE_TITLES[page] || page;
    document.getElementById('sidebar').classList.remove('open');

    if (page === 'location') {
      initMap();
      setTimeout(() => { if (map) map.invalidateSize(); }, 150);
    }
    if (page !== 'imu') {
      stopImuStream(false);
    }
    refreshCurrentPage();
  }

  document.querySelectorAll('.nav button').forEach(btn => {
    btn.addEventListener('click', () => switchPage(btn.dataset.page));
  });
  document.getElementById('menu-btn').addEventListener('click', () => {
    document.getElementById('sidebar').classList.toggle('open');
  });
  document.getElementById('btn-logout').addEventListener('click', () => {
    sessionStorage.removeItem(AUTH_KEY);
    window.location.href = '/login.html';
  });

  /* -------------------- 1. System Overview -------------------- */
  async function loadOverview() {
    const d = await api('/api/system');
    const cpu = d.cpu_usage_pct >= 0 ? d.cpu_usage_pct.toFixed(1) : 'N/A';
    document.getElementById('ov-cpu').textContent = d.cpu_usage_pct >= 0 ? cpu + '%' : 'N/A';
    const cpuBar = document.getElementById('ov-cpu-bar');
    cpuBar.style.width = (d.cpu_usage_pct >= 0 ? d.cpu_usage_pct : 0) + '%';
    cpuBar.className = 'bar-fill ' + (d.cpu_usage_pct > 80 ? 'err' : d.cpu_usage_pct > 55 ? 'warn' : 'ok');
    document.getElementById('ov-cpu-meta').textContent = `${d.chip_model} (${d.cores} cores) @ ${d.cpu_freq_mhz} MHz`;

    const m = d.memory;
    const usedInt = Math.max(0, m.internal_total - m.internal_free);
    const heapPct = m.internal_total > 0 ? Math.round((usedInt * 100) / m.internal_total) : 0;
    document.getElementById('ov-heap').textContent = `${Math.round(m.internal_free / 1024)} KB free`;
    const hBar = document.getElementById('ov-heap-bar');
    hBar.style.width = heapPct + '%';
    hBar.className = 'bar-fill ' + (heapPct > 85 ? 'err' : heapPct > 65 ? 'warn' : 'ok');
    document.getElementById('ov-heap-meta').textContent = `Used ${heapPct}% | Min free: ${Math.round(m.heap_min_free / 1024)} KB`;

    document.getElementById('ov-uptime').textContent = fmtUptime(d.uptime_sec);
    document.getElementById('ov-reset').textContent = 'Reset: ' + d.reset_reason;

    const c = d.connection;
    document.getElementById('ov-ppp-state').textContent = c.flight_mode ? 'FLIGHT MODE' : c.ppp_state.toUpperCase();
    document.getElementById('ov-ppp-ip').textContent = c.flight_mode ? 'RF off (GNSS active)' : ('IP: ' + (c.ppp_ip || 'Not assigned'));
    setBadge(document.getElementById('top-ppp-badge'),
      c.flight_mode ? 'RNDIS: flight mode' : ('RNDIS: ' + c.ppp_state),
      c.flight_mode ? 'badge-warn' : pppBadgeClass(c.ppp_state));
    document.getElementById('top-sig').textContent = c.rssi_dbm ? `${c.rssi_dbm} dBm (${c.signal_pct}%)` : '-- dBm';

    document.getElementById('ov-chip').textContent = `${d.chip_model} rev ${d.revision} (${d.cores} cores)`;
    document.getElementById('ov-idf').textContent = d.idf_version;
    document.getElementById('ov-app').textContent = d.app_version;
    document.getElementById('ov-psram').textContent = m.psram_total > 0
      ? `${fmtBytes(m.psram_free)} / ${fmtBytes(m.psram_total)}` : 'Not present';
    document.getElementById('ov-flash').textContent = fmtBytes(m.flash_size);
    document.getElementById('ov-spiffs').textContent = `${fmtBytes(m.spiffs_used)} / ${fmtBytes(m.spiffs_total)}`;

    document.getElementById('ov-wifi-ssid').textContent = d.wifi.ssid || '--';
    document.getElementById('ov-wifi-ip').textContent = `${d.wifi.ip || '--'} (Ch ${d.wifi.channel || '--'})`;
    document.getElementById('ov-oper').textContent = c.operator || '--';
    document.getElementById('ov-sig').textContent = c.rssi_dbm ? `${c.rssi_dbm} dBm (${c.signal_pct}%)` : 'No signal';
    document.getElementById('ov-usb').textContent = c.usb_connected ? 'Connected (GPIO19/20)' : 'Disconnected';
    document.getElementById('ov-uart').textContent = c.uart_ready ? 'Ready (GPIO18/17)' : 'Syncing...';

    /* Battery (MAX17048) */
    const b = d.battery;
    const batIcEl = document.getElementById('ov-bat-ic');
    if (b && b.present) {
      const bBar = document.getElementById('ov-bat-bar');
      if (b.state === 'usb_power' || b.usb_power) {
        setBadge(document.getElementById('top-bat-badge'), 'USB PWR', 'badge-info');
        setBadge(document.getElementById('ov-bat-badge'), 'USB Power', 'badge-info');
        document.getElementById('ov-bat-pct').textContent = 'USB Power';
        bBar.style.width = '100%';
        bBar.className = 'bar-fill ok';
        document.getElementById('ov-bat-v').textContent = `${b.voltage_v.toFixed(3)} V (USB rail)`;
        document.getElementById('ov-bat-rate').textContent = 'N/A (18650 isolated on USB)';
      } else {
        const pct = Math.round(b.percent);
        const arrow = b.state === 'charging' ? ' ↑' : b.state === 'discharging' ? ' ↓' : '';
        const bCls = b.state === 'charging' || b.state === 'full' ? 'badge-ok' : (pct > 25 ? 'badge-info' : 'badge-err');
        setBadge(document.getElementById('top-bat-badge'), `BAT: ${pct}%${arrow}`, bCls);
        setBadge(document.getElementById('ov-bat-badge'), b.state, bCls);
        document.getElementById('ov-bat-pct').textContent = `${b.percent.toFixed(1)}%`;
        bBar.style.width = `${Math.min(100, Math.max(0, b.percent))}%`;
        bBar.className = 'bar-fill ' + (pct > 40 ? 'ok' : pct > 20 ? 'warn' : 'err');
        document.getElementById('ov-bat-v').textContent = `${b.voltage_v.toFixed(3)} V`;
        const sign = b.crate_pct_per_hr > 0 ? '+' : '';
        document.getElementById('ov-bat-rate').textContent = `${sign}${b.crate_pct_per_hr.toFixed(2)} %/hr`;
      }
      if (batIcEl) {
        const verHex = typeof b.ic_version === 'number' ? `v0x${b.ic_version.toString(16).padStart(4, '0')}` : '--';
        const notes = [];
        if (b.hibernating) notes.push('Hibernating');
        if (b.status_flags) notes.push(`flags=0x${b.status_flags.toString(16).padStart(2, '0')}`);
        batIcEl.textContent = notes.length ? `${verHex} (${notes.join(', ')})` : `${verHex} (OK)`;
      }
    } else {
      setBadge(document.getElementById('top-bat-badge'), 'BAT: N/A', 'badge-warn');
      setBadge(document.getElementById('ov-bat-badge'), 'Not detected', 'badge-warn');
      document.getElementById('ov-bat-pct').textContent = 'N/A';
      document.getElementById('ov-bat-bar').style.width = '0%';
      document.getElementById('ov-bat-v').textContent = '-- V';
      document.getElementById('ov-bat-rate').textContent = '-- %/hr';
      if (batIcEl) batIcEl.textContent = '--';
    }

    /* Status LED (WS2812B) */
    const led = d.led;
    if (led) {
      const sw = document.getElementById('ov-led-swatch');
      sw.style.background = led.enabled ? led.color_hex : '#334155';
      sw.style.boxShadow = led.enabled ? `0 0 10px ${led.color_hex}` : 'none';
      setBadge(document.getElementById('ov-led-state'), led.enabled ? led.state.replace(/_/g, ' ') : 'OFF', led.enabled ? 'badge-info' : 'badge-warn');
      if (!ledFormDirty) {
        document.getElementById('led-bright').value = led.brightness;
        document.getElementById('led-bright-val').textContent = led.brightness;
        document.getElementById('led-color').value = led.color_hex;
        document.getElementById('led-enable').checked = !!led.enabled;
        document.getElementById('led-manual').checked = !!led.manual_override;
      }
    }

    /* MPU-6050 IMU */
    const imu = d.imu;
    if (imu && imu.present) {
      setBadge(document.getElementById('ov-imu-badge'), imu.in_motion ? 'Moving' : `Still (${imu.still_sec}s)`, imu.in_motion ? 'badge-ok' : 'badge-info');
      document.getElementById('ov-imu-tilt').textContent = `${imu.pitch_deg.toFixed(1)}° / ${imu.roll_deg.toFixed(1)}°`;
      const la = imu.linear_accel_ms2 || { x: 0, y: 0, z: 0 };
      document.getElementById('ov-imu-lin').textContent = `${la.x.toFixed(2)}, ${la.y.toFixed(2)}, ${la.z.toFixed(2)} m/s²`;
      document.getElementById('ov-imu-g').textContent = `${imu.linear_g.toFixed(2)} g`;
      document.getElementById('ov-imu-temp').textContent = `${imu.temp_c.toFixed(1)} °C`;
      document.getElementById('ov-imu-sleep').textContent = `Auto-sleep: ${imu.auto_sleep_enabled ? 'Active' : 'Inactive (ready)'}`;
    } else {
      setBadge(document.getElementById('ov-imu-badge'), 'Not connected', 'badge-warn');
      document.getElementById('ov-imu-tilt').textContent = '--° / --°';
      document.getElementById('ov-imu-lin').textContent = 'Connect GY-521';
      document.getElementById('ov-imu-g').textContent = '-- g';
      document.getElementById('ov-imu-temp').textContent = '-- °C';
      document.getElementById('ov-imu-sleep').textContent = 'GET /api/imu';
    }

    renderClientsTable('ov-clients-body', 'ov-client-count', d.clients || []);

    /* Overarching Operating Mode */
    const mode = d.device_mode === 'car_tracker' ? 'car_tracker' : 'wifi_ap';
    const modeSel = document.getElementById('ov-mode-select');
    if (modeSel && document.activeElement !== modeSel) {
      modeSel.value = mode;
    }
    const isTracker = mode === 'car_tracker';
    setBadge(document.getElementById('ov-mode-badge'), isTracker ? 'Car Tracker' : 'WiFi Access Point', isTracker ? 'badge-ok' : 'badge-info');
    document.getElementById('ov-mode-desc').textContent = isTracker
      ? 'Car Tracker: wakes on MPU-6050 movement, turns off idle Wi-Fi (2 min) and puts 4G in Flight Mode once GPS locks, wakes 4G on trip end to upload, then enters parked sleep.'
      : 'WiFi Access Point: always-on 4G Wi-Fi router; automatic GPS trip logging, server uploads, and auto-sleep are disabled.';
  }

  document.getElementById('ov-mode-select').addEventListener('change', async (e) => {
    const mode = e.target.value;
    try {
      const r = await api('/api/mode', { method: 'POST', body: { mode } });
      showToast(r.message || 'Operating mode updated', !r.ok);
      loadOverview().catch(() => {});
    } catch (err) {
      showToast('Failed to switch mode: ' + err.message, true);
    }
  });

  function renderClientsTable(tbodyId, countId, clients) {
    const tbody = document.getElementById(tbodyId);
    const cntEl = document.getElementById(countId);
    if (cntEl) cntEl.textContent = clients.length;
    setBadge(document.getElementById('top-clients-badge'), `AP: ${clients.length}`, clients.length > 0 ? 'badge-ok' : 'badge-info');
    if (!tbody) return;
    if (clients.length === 0) {
      tbody.innerHTML = '<tr><td colspan="6" class="card-sub">No Wi-Fi clients connected</td></tr>';
      return;
    }
    tbody.innerHTML = clients.map(cl => {
      const rssi = typeof cl.rssi === 'number' ? `${cl.rssi} dBm` : '--';
      const rCls = cl.rssi >= -60 ? 'badge-ok' : cl.rssi >= -75 ? 'badge-warn' : 'badge-err';
      return `
        <tr>
          <td style="font-family:monospace;">${escapeHtml(cl.mac)}</td>
          <td style="font-family:monospace;">${escapeHtml(cl.ip)}</td>
          <td><span class="badge ${rCls}">${rssi}</span></td>
          <td>${escapeHtml(cl.phy || 'Wi-Fi')}</td>
          <td>${fmtUptime(cl.connected_sec)}</td>
          <td><button class="btn btn-danger btn-sm" onclick="window._kickClient('${escapeHtml(cl.mac)}')">Disconnect</button></td>
        </tr>`;
    }).join('');
  }

  window._kickClient = async (mac) => {
    try {
      await api('/api/system/client_kick', { method: 'POST', body: { mac } });
      showToast('Client disconnected');
      refreshCurrentPage();
    } catch (e) { showToast('Failed to disconnect client', true); }
  };

  document.getElementById('btn-reboot').addEventListener('click', async () => {
    if (!confirm('Reboot the ESP32-S3 gateway now?')) return;
    await api('/api/system/reboot', { method: 'POST' });
    showToast('Rebooting ESP32...');
  });

  async function loadHardwareDump() {
    const card = document.getElementById('hw-dump-card');
    const out = document.getElementById('hw-dump-output');
    card.style.display = 'block';
    out.textContent = 'Querying /api/system/hardware...';
    try {
      const d = await api('/api/system/hardware');
      const c = d.chip || {};
      const ir = d.internal_ram || {};
      const ps = d.psram || {};
      const fl = d.flash || {};
      const parts = d.partitions || [];
      const kb = (b) => `${(b / 1024).toFixed(1)} KB`;
      const mb = (b) => `${(b / (1024 * 1024)).toFixed(2)} MB`;

      const lines = [
        '=== Chip Info ===',
        `  Model         : ${c.model} (rev v${c.revision_major}.${c.revision_minor}, ${c.cores} cores @ ${c.cpu_freq_mhz} MHz)`,
        `  Features      : Wi-Fi=${c.wifi ? 'Yes' : 'No'}, BLE=${c.ble ? 'Yes' : 'No'}, EmbFlash=${c.emb_flash ? 'Yes' : 'No'}, EmbPSRAM=${c.emb_psram ? 'Yes' : 'No'}`,
        `  ESP-IDF       : ${c.idf_version} | Reset Reason: ${c.reset_reason}`,
        '',
        '=== PSRAM (SPIRAM) ===',
        `  Detected      : ${ps.detected ? 'YES' : 'NO'}`,
        `  Bus Mode      : ${ps.mode} @ ${ps.speed_mhz} MHz`,
        `  Hardware Size : ${ps.hw_size} B (${mb(ps.hw_size)})`,
        `  Heap Total    : ${ps.heap_total} B (${kb(ps.heap_total)})`,
        `  Heap Free     : ${ps.heap_free} B (${kb(ps.heap_free)}) | Used: ${kb(ps.heap_used)}`,
        `  Min Free      : ${ps.heap_min_free} B (${kb(ps.heap_min_free)}) | Largest Block: ${kb(ps.largest_free_block)}`,
        '',
        '=== Internal SRAM ===',
        `  Total         : ${ir.total} B (${kb(ir.total)})`,
        `  Free          : ${ir.free} B (${kb(ir.free)}) | Used: ${kb(ir.used)}`,
        `  Min Free      : ${ir.min_free} B (${kb(ir.min_free)}) | Largest Block: ${kb(ir.largest_free_block)}`,
        '',
        '=== Flash & Filesystem ===',
        `  Flash Size    : ${fl.size_bytes} B (${(fl.size_mb || 0).toFixed(1)} MB)`,
        `  Flash Mode    : ${fl.mode} @ ${fl.freq}`,
        `  Filesystem    : ${fl.fs_type} (${kb(fl.fs_used)} used / ${kb(fl.fs_total)} total)`,
        '',
        '=== Partition Table ===',
        ...parts.map(p =>
          `  ${String(p.label).padEnd(14)} addr=${p.address}  size=${kb(p.size).padStart(10)}  (type=0x${p.type.toString(16).padStart(2,'0')} sub=0x${p.subtype.toString(16).padStart(2,'0')})`
        ),
      ];
      out.textContent = lines.join('\n');
    } catch (e) {
      out.textContent = 'Failed to fetch hardware dump: ' + e.message;
    }
  }

  document.getElementById('btn-hw-dump').addEventListener('click', loadHardwareDump);
  document.getElementById('btn-hw-refresh').addEventListener('click', loadHardwareDump);
  document.getElementById('btn-hw-close').addEventListener('click', () => {
    document.getElementById('hw-dump-card').style.display = 'none';
  });
  document.getElementById('btn-hw-copy').addEventListener('click', async () => {
    const txt = document.getElementById('hw-dump-output').textContent;
    try {
      await navigator.clipboard.writeText(txt);
      showToast('Hardware dump copied to clipboard');
    } catch (_) {
      showToast('Copy failed — select text manually', true);
    }
  });

  let ledFormDirty = false;
  document.getElementById('led-bright').addEventListener('input', (e) => {
    ledFormDirty = true;
    document.getElementById('led-bright-val').textContent = e.target.value;
  });
  document.getElementById('led-color').addEventListener('input', () => { ledFormDirty = true; });
  document.getElementById('led-color').addEventListener('change', () => { ledFormDirty = true; });
  document.getElementById('led-enable').addEventListener('change', () => { ledFormDirty = true; });
  document.getElementById('led-manual').addEventListener('change', () => { ledFormDirty = true; });

  document.getElementById('btn-led-apply').addEventListener('click', async () => {
    const body = {
      enabled: document.getElementById('led-enable').checked,
      brightness: parseInt(document.getElementById('led-bright').value, 10),
      manual_override: document.getElementById('led-manual').checked,
      color_hex: document.getElementById('led-color').value,
    };
    await api('/api/led', { method: 'POST', body });
    ledFormDirty = false;
    showToast('WS2812B LED settings updated');
    loadOverview();
  });

  document.getElementById('btn-led-flash').addEventListener('click', async () => {
    await api('/api/led', { method: 'POST', body: { flash: true } });
    showToast('LED test flash triggered');
  });

  document.getElementById('btn-imu-cal').addEventListener('click', async () => {
    const r = await api('/api/imu/calibrate', { method: 'POST' });
    showToast(r.ok ? 'MPU-6050 gyro calibration started (keep still)' : 'MPU-6050 not detected', !r.ok);
  });

  /* -------------------- 2. Network Statistics -------------------- */
  async function loadNetwork() {
    const d = await api('/api/network');
    setBadge(document.getElementById('net-ppp-badge'),
      d.flight_mode ? 'flight mode' : d.ppp_state,
      d.flight_mode ? 'badge-warn' : pppBadgeClass(d.ppp_state));
    setBadge(document.getElementById('top-ppp-badge'),
      d.flight_mode ? 'RNDIS: flight mode' : ('RNDIS: ' + d.ppp_state),
      d.flight_mode ? 'badge-warn' : pppBadgeClass(d.ppp_state));

    document.getElementById('net-uptime').textContent = d.ppp_state === 'connected' ? fmtUptime(d.ppp_uptime_sec) : '--';
    document.getElementById('net-ip').textContent = d.ip || '--';
    document.getElementById('net-mask').textContent = d.netmask || '--';
    document.getElementById('net-gw').textContent = d.gateway || '--';
    document.getElementById('net-dns1').textContent = d.dns1 || '--';
    document.getElementById('net-reconn').textContent = d.reconnect_count;
    document.getElementById('net-reason').textContent = d.last_disconnect_reason || 'None';

    const s = d.signal;
    document.getElementById('net-sig-dbm').textContent = s.rssi_dbm ? `${s.rssi_dbm} dBm (${s.percent}%)` : 'No Signal';
    document.getElementById('top-sig').textContent = s.rssi_dbm ? `${s.rssi_dbm} dBm (${s.percent}%)` : '-- dBm';
    const sb = document.getElementById('net-sig-bar');
    sb.style.width = s.percent + '%';
    sb.className = 'bar-fill ' + (s.percent >= 50 ? 'ok' : s.percent >= 25 ? 'warn' : 'err');
    document.getElementById('net-csq').textContent = `RSSI ${s.rssi} / BER ${s.ber}`;
    document.getElementById('net-oper').textContent = d.cellular.operator || '--';
    document.getElementById('net-apn').textContent = d.cellular.active_apn || '--';
    document.getElementById('net-pdp-ip').textContent = d.cellular.pdp_ip || '--';
    document.getElementById('net-reg').textContent = `${d.cellular.registration || '--'} (${d.cellular.cereg_stat})`;
    document.getElementById('net-cgreg').textContent = `${d.cellular.cgreg_text || '--'} (${d.cellular.cgreg_stat})`;
    document.getElementById('net-cgatt').textContent = d.cellular.cgatt ? 'Attached (1)' : 'Detached (0)';
    document.getElementById('net-cnsmod').textContent = d.cellular.cnsmod || '--';
    document.getElementById('net-tech').textContent = d.cellular.access_tech || '--';
    document.getElementById('net-lte').textContent = d.cellular.has_lte_metrics
      ? `${d.cellular.rsrp_dbm} dBm / ${d.cellular.rsrq_db.toFixed(1)} dB` : '--';
    document.getElementById('net-sim').textContent = d.cellular.iccid
      ? `${d.cellular.sim_status || '--'} (${d.cellular.iccid})` : (d.cellular.sim_status || '--');

    const t = d.traffic;
    const rt = d.routing || {};
    document.getElementById('net-def-netif').textContent = rt.default_netif || '--';
    document.getElementById('net-ap-napt').textContent = rt.ap_napt ? 'Enabled' : 'Disabled';
    document.getElementById('net-ip-fw').textContent = `${rt.ip_fw ?? 0} / ${rt.ip_rterr ?? 0} / ${rt.ip_drop ?? 0}`;
    document.getElementById('net-rx-pkts').textContent = `${fmtBytes(t.rx_bytes)} (${(t.rx_packets || 0).toLocaleString()} pkts)`;
    document.getElementById('net-tx-pkts').textContent = `${fmtBytes(t.tx_bytes)} (${(t.tx_packets || 0).toLocaleString()} pkts)`;

    renderClientsTable('net-clients-body', 'net-client-count', d.clients || []);
  }

  document.getElementById('btn-ppp-reconn').addEventListener('click', async () => {
    await api('/api/network/reconnect', { method: 'POST' });
    showToast('RNDIS reconnection triggered');
    loadNetwork();
  });

  document.getElementById('btn-ping').addEventListener('click', async () => {
    const target = document.getElementById('ping-host').value.trim() || '8.8.8.8';
    const count = parseInt(document.getElementById('ping-count').value, 10) || 4;
    const out = document.getElementById('ping-output');
    const btn = document.getElementById('btn-ping');
    btn.disabled = true;
    out.textContent = `Pinging ${target} (${count} packets)...`;
    try {
      const r = await api('/api/network/ping', { method: 'POST', body: { target, count } });
      out.textContent =
        `Target: ${r.target} (${r.resolved_ip || 'unresolved'})\n` +
        `Packets: Sent=${r.sent}, Received=${r.received}, Loss=${r.loss_pct.toFixed(1)}%\n` +
        (r.received > 0 ? `RTT (ms): min=${r.min_ms}, avg=${r.avg_ms}, max=${r.max_ms}` : 'Result: Request timed out / unreachable');
    } catch (e) {
      out.textContent = 'Ping failed: ' + e.message;
    } finally {
      btn.disabled = false;
    }
  });

  /* -------------------- 3. Modem Administration -------------------- */
  async function loadModemInfo() {
    const d = await api('/api/modem/info');
    document.getElementById('md-mfg').textContent = d.manufacturer || '--';
    document.getElementById('md-model').textContent = d.model || '--';
    document.getElementById('md-rev').textContent = d.revision || '--';
    document.getElementById('md-imei').textContent = d.imei || '--';
    document.getElementById('md-imsi').textContent = d.imsi || '--';
    document.getElementById('md-iccid').textContent = d.iccid || '--';
    document.getElementById('md-sim').textContent = d.sim_status || '--';
    setBadge(document.getElementById('modem-uart-badge'),
      d.uart_ready ? `UART${d.uart_port} READY` : `UART${d.uart_port} SYNCING`,
      d.uart_ready ? 'badge-ok' : 'badge-warn');
    const cfunBadge = document.getElementById('modem-cfun-badge');
    if (cfunBadge) {
      if (d.flight_mode) {
        setBadge(cfunBadge, 'Flight Mode (CFUN=4)', 'badge-warn');
      } else if (d.cfun_mode === 1) {
        setBadge(cfunBadge, 'Normal (CFUN=1)', 'badge-ok');
      } else if (typeof d.cfun_mode === 'number' && d.cfun_mode >= 0) {
        setBadge(cfunBadge, `CFUN=${d.cfun_mode}`, 'badge-info');
      } else {
        setBadge(cfunBadge, 'CFUN: --', 'badge-info');
      }
    }
    document.getElementById('modem-uart-banner').textContent =
      `Dedicated UART${d.uart_port} (TX=GPIO${d.uart_tx_gpio}, RX=GPIO${d.uart_rx_gpio}, ${d.uart_baud} baud) — ` +
      (d.flight_mode
        ? 'Modem is in Flight Mode (AT+CFUN=4): cellular RF & RNDIS off, GNSS remains active.'
        : `AT commands execute independently while USB RNDIS (${d.ppp_state.toUpperCase()}) stays uninterrupted.`);
  }

  async function sendAT(cmd) {
    cmd = (cmd || '').trim();
    if (!cmd) return;
    const term = document.getElementById('at-terminal');
    const btn = document.getElementById('btn-at-send');
    btn.disabled = true;

    const line = document.createElement('div');
    line.innerHTML = `<span class="term-cmd">&gt; ${escapeHtml(cmd)}</span>`;
    term.appendChild(line);
    term.scrollTop = term.scrollHeight;

    try {
      const r = await api('/api/modem/at', { method: 'POST', body: { cmd, timeout_ms: 4000 } });
      const resEl = document.createElement('div');
      const cls = r.status === 'ok' ? 'term-ok' : 'term-err';
      resEl.innerHTML =
        `<div>${escapeHtml(r.response || '(no output)')}</div>` +
        `<div class="term-meta">[<span class="${cls}">${r.status.toUpperCase()}</span> in ${r.elapsed_ms} ms]</div>\n`;
      term.appendChild(resEl);
    } catch (e) {
      const errEl = document.createElement('div');
      errEl.className = 'term-err';
      errEl.textContent = 'Request failed: ' + e.message;
      term.appendChild(errEl);
    } finally {
      btn.disabled = false;
      term.scrollTop = term.scrollHeight;
    }
  }

  function escapeHtml(s) {
    return String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
  }

  document.getElementById('at-form').addEventListener('submit', (e) => {
    e.preventDefault();
    const inp = document.getElementById('at-input');
    sendAT(inp.value);
    inp.value = '';
  });
  document.getElementById('at-presets').addEventListener('click', (e) => {
    if (e.target.dataset.cmd) sendAT(e.target.dataset.cmd);
  });
  document.getElementById('btn-at-clear').addEventListener('click', () => {
    document.getElementById('at-terminal').textContent = '';
  });
  document.getElementById('btn-modem-flight-on').addEventListener('click', async () => {
    if (!confirm('Put the modem into Flight Mode (AT+CFUN=4)? Cellular RF and RNDIS will disconnect, while GNSS stays active.')) return;
    const btn = document.getElementById('btn-modem-flight-on');
    btn.disabled = true;
    try {
      const r = await api('/api/modem/flight_mode', { method: 'POST', body: { enable: true } });
      showToast(r.message || (r.ok ? 'Flight mode enabled' : 'Failed to enable flight mode'), !r.ok);
      loadModemInfo();
    } catch (e) {
      showToast('Flight mode request failed: ' + e.message, true);
    } finally {
      btn.disabled = false;
    }
  });
  document.getElementById('btn-modem-flight-off').addEventListener('click', async () => {
    const btn = document.getElementById('btn-modem-flight-off');
    btn.disabled = true;
    try {
      const r = await api('/api/modem/flight_mode', { method: 'POST', body: { enable: false } });
      showToast(r.message || (r.ok ? 'Normal mode enabled' : 'Failed to enable normal mode'), !r.ok);
      loadModemInfo();
    } catch (e) {
      showToast('Normal mode request failed: ' + e.message, true);
    } finally {
      btn.disabled = false;
    }
  });
  document.getElementById('btn-modem-soft-reset').addEventListener('click', async () => {
    if (!confirm('Issue AT+CFUN=1,1 soft reset to the 4G modem?')) return;
    const r = await api('/api/modem/reset', { method: 'POST', body: { hard: false } });
    showToast(r.message || (r.ok ? 'Soft reset scheduled' : 'Reset already in progress'), !r.ok);
  });
  document.getElementById('btn-modem-hard-reset').addEventListener('click', async () => {
    if (!confirm('Power-cycle the 4G modem via GPIO33 VVBAT MOSFET?')) return;
    const r = await api('/api/modem/reset', { method: 'POST', body: { hard: true } });
    showToast(r.message || (r.ok ? 'Hardware power cycle scheduled' : 'Reset already in progress'), !r.ok);
  });
  document.getElementById('btn-modem-clear-apn').addEventListener('click', async () => {
    if (!confirm('Flush stored CID 1 APN (AT+CFUN=0 -> AT+CGDCONT=1,"IP","" -> AT+CFUN=1) and reconnect RNDIS?')) return;
    const btn = document.getElementById('btn-modem-clear-apn');
    btn.disabled = true;
    try {
      const r = await api('/api/modem/clear_apn', { method: 'POST' });
      showToast(r.message || (r.ok ? 'Stored APN cleared' : 'Failed to clear APN'), !r.ok);
    } finally {
      btn.disabled = false;
    }
  });

  async function loadUsbEnumeration() {
    const out = document.getElementById('usb-enum-output');
    out.textContent = 'Querying /api/modem/usb...';
    try {
      const d = await api('/api/modem/usb');
      const devs = d.devices || [];
      const sup = d.supported || [];
      const lines = [];

      lines.push(`=== Connected USB Host Devices (${devs.length}) ===`);
      if (devs.length === 0) {
        lines.push('  No USB devices currently enumerated on ESP32-S3 USB Host (GPIO19/20).');
        lines.push('  Check: SW2 "USB" DIP switch = OFF, modem powered ON (GPIO33 HIGH or "4G" = ON).');
      } else {
        devs.forEach((dev, idx) => {
          const matchStr = dev.matched_modem
            ? `MATCHED (${dev.matched_name}, RNDIS itf=${dev.matched_ppp_itf})`
            : 'NO RNDIS IAD FOUND (ensure modem USB mode is RNDIS)';
          lines.push(`  [${idx}] addr=${dev.dev_addr}  VID=${dev.vid}  PID=${dev.pid}  USB ${dev.usb_version}  bcdDev=${dev.bcd_device}  class=${dev.device_class}`);
          lines.push(`      Status: ${matchStr}`);
          const intfs = dev.interfaces || [];
          lines.push(`      Interfaces (${intfs.length}):`);
          intfs.forEach((itf) => {
            const epList = (itf.endpoints || [])
              .map(ep => `${ep.addr} ${ep.dir} ${ep.type}(${ep.mps})`)
              .join(', ');
            lines.push(`        itf #${String(itf.num).padStart(2)} (alt ${itf.alt}) class=${itf.class}  EPs: ${epList || 'none'}`);
          });
        });
      }

      lines.push('');
      lines.push(`=== Known RNDIS Modem VID:PIDs (${sup.length}, auto-matches any RNDIS IAD) ===`);
      sup.forEach((s) => {
        lines.push(`  ${s.vid}:${s.pid}  RNDIS_IAD=auto  ${s.name}`);
      });

      out.textContent = lines.join('\n');
    } catch (e) {
      out.textContent = 'Failed to enumerate USB devices: ' + e.message;
    }
  }

  document.getElementById('btn-usb-enum').addEventListener('click', loadUsbEnumeration);
  document.getElementById('btn-usb-copy').addEventListener('click', () => {
    const text = document.getElementById('usb-enum-output').textContent;
    if (navigator.clipboard) {
      navigator.clipboard.writeText(text).then(() => showToast('USB enumeration copied'));
    } else {
      showToast('Copy from output box manually');
    }
  });

  /* -------------------- 3b. SMS Messages -------------------- */
  async function loadSms() {
    const listEl = document.getElementById('sms-list');
    const stEl = document.getElementById('sms-storage-info');
    listEl.innerHTML = '<div class="card-sub">Loading SMS messages from modem...</div>';
    try {
      const d = await api('/api/sms');
      if (d.storage) {
        stEl.textContent = `Storage (${d.storage.mem || 'SM'}): ${d.storage.used} / ${d.storage.total} used`;
      }
      const msgs = d.messages || [];
      if (!d.ok) {
        listEl.innerHTML = '<div class="card-sub" style="color:var(--err);">Modem UART1 did not respond to SMS query.</div>';
        return;
      }
      if (msgs.length === 0) {
        listEl.innerHTML = '<div class="card-sub">No SMS messages stored.</div>';
        return;
      }
      listEl.innerHTML = msgs.slice().reverse().map(m => {
        const isUnread = (m.status || '').includes('UNREAD');
        const bCls = isUnread ? 'badge-ok' : 'badge-info';
        return `
          <div class="sms-item">
            <div class="sms-head">
              <div class="row-inline">
                <span class="badge ${bCls}">#${m.index} ${escapeHtml(m.status || 'MSG')}</span>
                <span class="sms-sender">${escapeHtml(m.sender || 'Unknown')}</span>
              </div>
              <span class="sms-time">${escapeHtml(m.timestamp || '')}</span>
            </div>
            <div class="sms-body">${escapeHtml(m.body || '')}</div>
            <div class="row-inline">
              <button class="btn btn-secondary btn-sm" onclick="window._replySms('${escapeHtml(m.sender || '')}')">Reply</button>
              <button class="btn btn-danger btn-sm" onclick="window._deleteSms(${m.index})">Delete</button>
            </div>
          </div>`;
      }).join('');
    } catch (e) {
      listEl.innerHTML = `<div class="card-sub" style="color:var(--err);">Error: ${escapeHtml(e.message)}</div>`;
    }
  }

  window._replySms = (sender) => {
    document.getElementById('sms-to').value = sender;
    document.getElementById('sms-text').focus();
  };

  window._deleteSms = async (idx) => {
    if (!confirm(`Delete SMS #${idx}?`)) return;
    const r = await api('/api/sms/delete', { method: 'POST', body: { index: idx } });
    if (r.ok) {
      showToast(`SMS #${idx} deleted`);
      loadSms();
    } else {
      showToast('Failed to delete SMS', true);
    }
  };

  document.getElementById('sms-text').addEventListener('input', (e) => {
    document.getElementById('sms-chars').textContent = e.target.value.length;
  });

  document.getElementById('sms-send-form').addEventListener('submit', async (e) => {
    e.preventDefault();
    const to = document.getElementById('sms-to').value.trim();
    const text = document.getElementById('sms-text').value;
    const btn = document.getElementById('btn-sms-send');
    const st = document.getElementById('sms-send-status');
    btn.disabled = true;
    st.textContent = 'Sending SMS via UART1...';
    try {
      const r = await api('/api/sms/send', { method: 'POST', body: { to, text } });
      if (r.ok) {
        st.textContent = `Sent successfully (MR #${r.mr})`;
        showToast('SMS sent!');
        document.getElementById('sms-text').value = '';
        document.getElementById('sms-chars').textContent = '0';
      } else {
        st.textContent = `Failed: ${r.error || 'Unknown error'}`;
        showToast('SMS send failed', true);
      }
    } catch (err) {
      st.textContent = 'Error: ' + err.message;
      showToast('SMS send error', true);
    } finally {
      btn.disabled = false;
    }
  });

  document.getElementById('btn-sms-refresh').addEventListener('click', () => loadSms());
  document.getElementById('btn-sms-del-all').addEventListener('click', async () => {
    if (!confirm('Delete ALL stored SMS messages?')) return;
    const r = await api('/api/sms/delete', { method: 'POST', body: { all: true } });
    if (r.ok) {
      showToast('All SMS messages deleted');
      loadSms();
    } else {
      showToast('Failed to delete all SMS', true);
    }
  });

  /* -------------------- 3c. IMU / Motion Live Feed -------------------- */
  let imuTimer = null;
  let imuInFlight = false;
  const IMU_MAX_LOG_LINES = 80;
  let imuLogLines = [];

  function drawHorizon(pitchDeg, rollDeg) {
    const canvas = document.getElementById('imu-horizon');
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    const w = canvas.width, h = canvas.height;
    const cx = w / 2, cy = h / 2;

    ctx.clearRect(0, 0, w, h);
    ctx.save();
    ctx.beginPath();
    ctx.arc(cx, cy, cx - 2, 0, Math.PI * 2);
    ctx.clip();

    ctx.translate(cx, cy);
    ctx.rotate((-rollDeg || 0) * Math.PI / 180);
    const pitchPx = Math.max(-90, Math.min(90, (pitchDeg || 0) * 2.2));

    /* Sky */
    ctx.fillStyle = '#0c4a6e';
    ctx.fillRect(-w, -h + pitchPx, w * 2, h);
    /* Ground */
    ctx.fillStyle = '#3f2e1d';
    ctx.fillRect(-w, pitchPx, w * 2, h);
    /* Horizon line */
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(-w, pitchPx);
    ctx.lineTo(w, pitchPx);
    ctx.stroke();

    /* Pitch ticks */
    ctx.strokeStyle = 'rgba(226,232,240,0.45)';
    ctx.lineWidth = 1;
    for (let deg = -30; deg <= 30; deg += 10) {
      if (deg === 0) continue;
      const y = pitchPx - deg * 2.2;
      const len = deg % 20 === 0 ? 28 : 16;
      ctx.beginPath();
      ctx.moveTo(-len, y);
      ctx.lineTo(len, y);
      ctx.stroke();
    }
    ctx.restore();

    /* Fixed vehicle reticle */
    ctx.strokeStyle = '#f59e0b';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.moveTo(cx - 32, cy);
    ctx.lineTo(cx - 10, cy);
    ctx.moveTo(cx + 10, cy);
    ctx.lineTo(cx + 32, cy);
    ctx.arc(cx, cy, 3, 0, Math.PI * 2);
    ctx.stroke();
  }

  async function pollImuOnce(appendLog) {
    if (imuInFlight) return;
    imuInFlight = true;
    try {
      const d = await api('/api/imu');
      if (!d.present) {
        setBadge(document.getElementById('imu-motion-badge'), 'Not detected', 'badge-warn');
        drawHorizon(0, 0);
        if (appendLog) {
          document.getElementById('imu-stream-log').textContent =
            'MPU-6050 not detected on I2C1 (SDA=GPIO1, SCL=GPIO42). Check wiring and refresh.';
        }
        return;
      }

      setBadge(document.getElementById('imu-motion-badge'),
        d.in_motion ? 'Moving' : `Still (${d.still_sec}s)`,
        d.in_motion ? 'badge-ok' : 'badge-info');

      document.getElementById('imu-pitch').textContent = `${d.pitch_deg.toFixed(1)}°`;
      document.getElementById('imu-roll').textContent = `${d.roll_deg.toFixed(1)}°`;
      drawHorizon(d.pitch_deg, d.roll_deg);

      const la = d.linear_accel_ms2 || { x: 0, y: 0, z: 0 };
      const ra = d.accel_ms2 || { x: 0, y: 0, z: 0 };
      const gy = d.gyro_dps || { x: 0, y: 0, z: 0 };

      document.getElementById('imu-gforce').textContent = `${d.linear_g.toFixed(3)} g`;
      document.getElementById('imu-lin-x').textContent = `${la.x.toFixed(2)} m/s²`;
      document.getElementById('imu-lin-y').textContent = `${la.y.toFixed(2)} m/s²`;
      document.getElementById('imu-lin-z').textContent = `${la.z.toFixed(2)} m/s²`;
      document.getElementById('imu-raw-x').textContent = `${ra.x.toFixed(2)} m/s²`;
      document.getElementById('imu-raw-y').textContent = `${ra.y.toFixed(2)} m/s²`;
      document.getElementById('imu-raw-z').textContent = `${ra.z.toFixed(2)} m/s²`;
      document.getElementById('imu-gyro').textContent = `${gy.x.toFixed(1)}, ${gy.y.toFixed(1)}, ${gy.z.toFixed(1)} °/s`;
      document.getElementById('imu-temp').textContent = `${d.temp_c.toFixed(1)} °C`;
      document.getElementById('imu-still').textContent = `${d.still_sec} s`;
      document.getElementById('imu-cal-state').textContent = d.calibrated ? 'Yes' : 'No';
      document.getElementById('imu-sleep-state').textContent = d.auto_sleep_enabled
        ? `Active (${d.idle_timeout_sec}s)` : 'Inactive (ready)';

      if (appendLog) {
        const ts = new Date().toLocaleTimeString();
        const line = `[${ts}] Pitch:${d.pitch_deg.toFixed(1).padStart(6)}°  Roll:${d.roll_deg.toFixed(1).padStart(6)}° | ` +
                     `LinAcc(${la.x.toFixed(2)}, ${la.y.toFixed(2)}, ${la.z.toFixed(2)}) m/s²  ${d.linear_g.toFixed(2)}g | ` +
                     `Gyro(${gy.x.toFixed(1)}, ${gy.y.toFixed(1)}, ${gy.z.toFixed(1)}) dps | ${d.temp_c.toFixed(1)}°C`;
        imuLogLines.push(line);
        if (imuLogLines.length > IMU_MAX_LOG_LINES) imuLogLines.shift();
        const logEl = document.getElementById('imu-stream-log');
        logEl.textContent = imuLogLines.join('\n');
        logEl.scrollTop = logEl.scrollHeight;
      }
    } catch (_) {
    } finally {
      imuInFlight = false;
    }
  }

  function startImuStream() {
    stopImuStream(false);
    const rateMs = parseInt(document.getElementById('imu-rate').value, 10) || 200;
    setBadge(document.getElementById('imu-page-badge'), `Live (${Math.round(1000 / rateMs)} Hz)`, 'badge-ok');
    pollImuOnce(true);
    imuTimer = setInterval(() => {
      if (!document.hidden && currentPage === 'imu') pollImuOnce(true);
    }, rateMs);
  }

  function stopImuStream(updateCheckbox = true) {
    if (imuTimer) {
      clearInterval(imuTimer);
      imuTimer = null;
    }
    if (updateCheckbox) {
      const cb = document.getElementById('imu-live-toggle');
      if (cb) cb.checked = false;
    }
    const badge = document.getElementById('imu-page-badge');
    if (badge) setBadge(badge, 'Stream Off', 'badge-warn');
  }

  document.getElementById('imu-live-toggle').addEventListener('change', (e) => {
    if (e.target.checked) startImuStream();
    else stopImuStream(false);
  });

  document.getElementById('imu-rate').addEventListener('change', () => {
    if (document.getElementById('imu-live-toggle').checked) startImuStream();
  });

  document.getElementById('btn-imu-clear').addEventListener('click', () => {
    imuLogLines = [];
    document.getElementById('imu-stream-log').textContent = '';
  });

  document.getElementById('btn-imu-page-cal').addEventListener('click', async () => {
    const r = await api('/api/imu/calibrate', { method: 'POST' });
    showToast(r.ok ? 'MPU-6050 gyro calibration started (keep still)' : 'MPU-6050 not detected', !r.ok);
  });

  function updateImuLogUi(d) {
    const badge = document.getElementById('imu-log-badge');
    const stats = document.getElementById('imu-log-stats');
    if (!badge || !stats) return;
    if (d.active) {
      setBadge(badge, 'Recording', 'badge-ok');
    } else if (d.file_exists) {
      setBadge(badge, 'Stopped (Saved)', 'badge-info');
    } else {
      setBadge(badge, 'Stopped', 'badge-warn');
    }
    stats.textContent = `${d.samples_logged || 0} samples (${fmtBytes(d.file_bytes || 0)})`;
    const dlBtn = document.getElementById('btn-imu-log-download');
    if (dlBtn) dlBtn.disabled = !d.file_exists;
  }

  async function refreshImuLogStatus() {
    try {
      const d = await api('/api/imu/log');
      updateImuLogUi(d);
    } catch (_) {}
  }

  document.getElementById('btn-imu-log-start').addEventListener('click', async () => {
    const r = await api('/api/imu/log', { method: 'POST', body: { action: 'start' } });
    updateImuLogUi(r);
    showToast(r.ok ? 'MPU data logger started' : 'Failed to start MPU logger (check sensor)', !r.ok);
  });

  document.getElementById('btn-imu-log-stop').addEventListener('click', async () => {
    const r = await api('/api/imu/log', { method: 'POST', body: { action: 'stop' } });
    updateImuLogUi(r);
    showToast('MPU data logger stopped');
  });

  document.getElementById('btn-imu-log-clear').addEventListener('click', async () => {
    const r = await api('/api/imu/log', { method: 'POST', body: { action: 'clear' } });
    updateImuLogUi(r);
    showToast('MPU data log cleared');
  });

  document.getElementById('btn-imu-log-download').addEventListener('click', async () => {
    try {
      const res = await fetch('/api/imu/log/download', { headers: { Authorization: authHeader } });
      if (res.status === 401) {
        try { sessionStorage.removeItem(AUTH_KEY); } catch (_) {}
        window.location.replace('/login.html');
        return;
      }
      if (!res.ok) {
        showToast('No MPU log file available', true);
        return;
      }
      const blob = await res.blob();
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url;
      a.download = 'mpu_log.csv';
      document.body.appendChild(a);
      a.click();
      a.remove();
      URL.revokeObjectURL(url);
    } catch (e) {
      showToast('Download failed: ' + e.message, true);
    }
  });

  /* -------------------- 4. Location (OpenStreetMap) -------------------- */
  let leafletLoading = false;
  function loadLeafletAsync() {
    if (typeof L !== 'undefined' || leafletLoading) return;
    leafletLoading = true;
    const css = document.createElement('link');
    css.rel = 'stylesheet';
    css.href = 'https://unpkg.com/leaflet@1.9.4/dist/leaflet.css';
    css.crossOrigin = '';
    document.head.appendChild(css);

    const js = document.createElement('script');
    js.src = 'https://unpkg.com/leaflet@1.9.4/dist/leaflet.js';
    js.crossOrigin = '';
    js.async = true;
    js.onload = () => {
      leafletLoading = false;
      if (currentPage === 'location') {
        initMap();
        loadLocation().catch(() => {});
      }
    };
    js.onerror = () => { leafletLoading = false; };
    document.body.appendChild(js);
  }

  function initMap() {
    if (map) return;
    const container = document.getElementById('osm-map');
    if (typeof L === 'undefined') {
      container.innerHTML = '<div style="padding:20px;color:var(--muted);">OpenStreetMap (Leaflet) tiles require internet access on your browser. GPS coordinates and history are still displayed below.</div>';
      loadLeafletAsync();
      return;
    }
    container.innerHTML = '';
    map = L.map('osm-map').setView([20, 0], 2);
    L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
      maxZoom: 19,
      attribution: '&copy; OpenStreetMap contributors',
    }).addTo(map);
    trackPolyline = L.polyline([], { color: '#38bdf8', weight: 3 }).addTo(map);
  }

  async function loadLocation() {
    const d = await api('/api/location');
    document.getElementById('loc-pwr').textContent = d.gnss_powered ? 'Powered ON' : (d.gnss_enabled ? 'Starting...' : 'Disabled');
    const histInp = document.getElementById('loc-hist-limit');
    if (document.activeElement !== histInp) histInp.value = d.history_limit;

    const c = d.current;
    const qualEl = document.getElementById('loc-quality-badge');
    if (c && c.valid) {
      const fixLabel = c.fix_mode === 2 ? '2D Fix' : '3D Fix';
      setBadge(document.getElementById('loc-fix-badge'), fixLabel, 'badge-ok');
      document.getElementById('loc-lat').textContent = c.lat.toFixed(6);
      document.getElementById('loc-lon').textContent = c.lon.toFixed(6);
      document.getElementById('loc-alt').textContent = `${c.alt.toFixed(1)} m`;
      document.getElementById('loc-spd').textContent = `${c.speed_kn.toFixed(1)} kn (${(c.speed_kn * 1.852).toFixed(1)} km/h)`;
      document.getElementById('loc-crs').textContent = `${c.course.toFixed(1)}°`;
      document.getElementById('loc-utc').textContent = `${c.utc || '--'} / ${c.date || '--'}`;
      const dopQ = c.hdop > 0 ? (c.hdop <= 2.0 ? 'Ideal' : c.hdop <= 5.0 ? 'Moderate' : 'Poor') : '';
      document.getElementById('loc-dop').textContent = c.pdop > 0 || c.hdop > 0
        ? `${c.pdop.toFixed(2)} / ${c.hdop.toFixed(2)} / ${c.vdop.toFixed(2)}${dopQ ? ' (' + dopQ + ')' : ''}`
        : '--';

      const totSvs = c.total_svs || 0;
      let qScore = 0;
      if (!c.hdop || c.hdop <= 0) qScore += 30;
      else if (c.hdop <= 1.0) qScore += 60;
      else if (c.hdop <= 2.0) qScore += 50;
      else if (c.hdop <= 3.0) qScore += 40;
      else if (c.hdop <= 5.0) qScore += 25;
      else if (c.hdop <= 10.0) qScore += 10;
      qScore += Math.min(Math.floor((totSvs * 25) / 10), 25);
      qScore += c.fix_mode === 3 ? 15 : (c.fix_mode === 2 ? 5 : 0);
      const qLabel = qScore >= 80 ? 'Excellent' : qScore >= 60 ? 'Good' : qScore >= 40 ? 'Fair' : 'Poor';
      const qCls = qScore >= 80 ? 'badge-ok' : qScore >= 60 ? 'badge-info' : qScore >= 40 ? 'badge-warn' : 'badge-err';
      setBadge(qualEl, `${qLabel} (${qScore}%)`, qCls);
    } else {
      setBadge(document.getElementById('loc-fix-badge'), 'Acquiring...', 'badge-warn');
      setBadge(qualEl, 'No Fix (0%)', 'badge-warn');
      document.getElementById('loc-dop').textContent = '--';
    }
    if (c) {
      const tot = c.total_svs || 0;
      document.getElementById('loc-svs-total').textContent = tot > 0 ? `${tot} locked` : '0';
      document.getElementById('loc-svs-const').textContent =
        `${c.gps_svs || 0} / ${c.glonass_svs || 0} / ${c.beidou_svs || 0} / ${c.galileo_svs || 0}`;
    }

    const hist = d.history || [];
    document.getElementById('loc-hist-count').textContent = `${hist.length} / ${d.history_limit}`;
    const tbody = document.getElementById('loc-hist-body');
    if (hist.length === 0) {
      tbody.innerHTML = '<tr><td colspan="6" class="card-sub">No GNSS fixes recorded yet</td></tr>';
    } else {
      tbody.innerHTML = hist.slice().reverse().map((pt, idx) => `
        <tr class="clickable" onclick="window._focusMap(${pt.lat}, ${pt.lon})">
          <td>${hist.length - idx}</td>
          <td>${pt.utc || '--'} ${pt.date || ''}</td>
          <td style="font-family:monospace;">${pt.lat.toFixed(6)}</td>
          <td style="font-family:monospace;">${pt.lon.toFixed(6)}</td>
          <td>${pt.alt.toFixed(1)}</td>
          <td>${pt.speed_kn.toFixed(1)}</td>
        </tr>`).join('');
    }

    if (map && typeof L !== 'undefined') {
      const latlngs = hist.map(p => [p.lat, p.lon]);
      trackPolyline.setLatLngs(latlngs);

      historyMarkers.forEach(m => map.removeLayer(m));
      historyMarkers = hist.slice(0, -1).map((p, i) =>
        L.circleMarker([p.lat, p.lon], { radius: 4, color: '#38bdf8', fillOpacity: 0.7 })
          .bindPopup(`#${i + 1}: ${p.lat.toFixed(6)}, ${p.lon.toFixed(6)}<br>UTC: ${p.utc || '--'}`)
          .addTo(map)
      );

      if (c && c.valid) {
        if (!currentMarker) {
          currentMarker = L.marker([c.lat, c.lon]).addTo(map);
        } else {
          currentMarker.setLatLng([c.lat, c.lon]);
        }
        currentMarker.bindPopup(`<b>Current Position</b><br>${c.lat.toFixed(6)}, ${c.lon.toFixed(6)}<br>Alt: ${c.alt.toFixed(1)} m`);
        if (document.getElementById('loc-autocenter').checked) {
          map.setView([c.lat, c.lon], Math.max(map.getZoom(), 15));
        }
      }
    }
  }

  window._focusMap = (lat, lon) => {
    document.getElementById('loc-autocenter').checked = false;
    if (map) map.setView([lat, lon], 16);
  };

  document.getElementById('btn-loc-fit').addEventListener('click', () => {
    if (map && trackPolyline && trackPolyline.getLatLngs().length > 0) {
      document.getElementById('loc-autocenter').checked = false;
      map.fitBounds(trackPolyline.getBounds().pad(0.2));
    }
  });

  document.getElementById('btn-loc-save-limit').addEventListener('click', async () => {
    const limit = parseInt(document.getElementById('loc-hist-limit').value, 10);
    if (!limit || limit < 1 || limit > 200) {
      showToast('History size must be 1–200', true);
      return;
    }
    await api('/api/settings', { method: 'POST', body: { gnss: { history_limit: limit } } });
    showToast(`Location history size set to ${limit}`);
    loadLocation();
  });

  document.getElementById('btn-loc-clear').addEventListener('click', async () => {
    await api('/api/location/clear', { method: 'POST' });
    showToast('Location history cleared');
    loadLocation();
  });

  /* -------------------- 5. General Settings -------------------- */
  async function loadSettings() {
    const d = await api('/api/settings');
    if (d.wifi) {
      document.getElementById('set-ssid').value = d.wifi.ap_ssid || '';
      document.getElementById('set-pass').value = d.wifi.ap_password || '';
      document.getElementById('set-auth').value = d.wifi.authmode || 'WPA_WPA2_PSK';
      document.getElementById('set-ch').value = d.wifi.channel || 6;
      document.getElementById('set-bw').value = String(d.wifi.bandwidth || 40);
      document.getElementById('set-maxsta').value = d.wifi.max_connection || 10;
      document.getElementById('set-hidden').checked = !!d.wifi.ssid_hidden;
    }
    if (d.cellular) {
      document.getElementById('set-pdp-en').checked = !!d.cellular.pdp_enable;
      document.getElementById('set-apn').value = d.cellular.apn || '';
      document.getElementById('set-apn-auth').value = String(d.cellular.apn_auth ?? 0);
      document.getElementById('set-apn-user').value = d.cellular.apn_user || '';
      document.getElementById('set-apn-pass').value = d.cellular.apn_pass || '';
      document.getElementById('set-auto-reconn').checked = !!d.cellular.auto_reconnect;
    }
    if (d.gnss) {
      document.getElementById('set-gnss-en').checked = !!d.gnss.enable;
      document.getElementById('set-gps-poll').value = d.gnss.poll_interval_sec || 10;
      document.getElementById('set-gps-hist').value = d.gnss.history_limit || 50;
    }
    if (d.auth) {
      document.getElementById('set-web-user').value = d.auth.username || 'esp32';
      document.getElementById('set-web-pass').value = '';
    }
  }

  async function saveSettings(reboot = false) {
    const payload = {
      wifi: {
        ap_ssid: document.getElementById('set-ssid').value.trim(),
        ap_password: document.getElementById('set-pass').value,
        authmode: document.getElementById('set-auth').value,
        channel: parseInt(document.getElementById('set-ch').value, 10),
        bandwidth: parseInt(document.getElementById('set-bw').value, 10),
        max_connection: parseInt(document.getElementById('set-maxsta').value, 10),
        ssid_hidden: document.getElementById('set-hidden').checked,
      },
      cellular: {
        pdp_enable: document.getElementById('set-pdp-en').checked,
        apn: document.getElementById('set-apn').value.trim(),
        apn_auth: parseInt(document.getElementById('set-apn-auth').value, 10) || 0,
        apn_user: document.getElementById('set-apn-user').value.trim(),
        apn_pass: document.getElementById('set-apn-pass').value,
        auto_reconnect: document.getElementById('set-auto-reconn').checked,
      },
      gnss: {
        enable: document.getElementById('set-gnss-en').checked,
        poll_interval_sec: parseInt(document.getElementById('set-gps-poll').value, 10),
        history_limit: parseInt(document.getElementById('set-gps-hist').value, 10),
      },
      auth: {
        username: document.getElementById('set-web-user').value.trim(),
      },
      reboot,
    };
    const newPass = document.getElementById('set-web-pass').value;
    if (newPass) payload.auth.password = newPass;

    try {
      const r = await api('/api/settings', { method: 'POST', body: payload });
      if (newPass) {
        authHeader = 'Basic ' + btoa(payload.auth.username + ':' + newPass);
        sessionStorage.setItem(AUTH_KEY, authHeader);
      }
      if (r.rebooting) {
        showToast('Settings saved. Rebooting ESP32...');
      } else if (r.reboot_recommended) {
        showToast('Settings saved. Reboot to apply Wi-Fi SoftAP changes.');
      } else {
        showToast('Settings saved and applied.');
      }
    } catch (e) {
      showToast('Failed to save settings: ' + e.message, true);
    }
  }

  document.getElementById('settings-form').addEventListener('submit', (e) => {
    e.preventDefault();
    saveSettings(false);
  });
  document.getElementById('btn-save-reboot').addEventListener('click', () => {
    if (confirm('Save settings and reboot ESP32-S3?')) saveSettings(true);
  });

  /* -------------------- 6. Trip Logger -------------------- */
  let tripFormLoaded = false;

  async function loadTrip(populateForm = false) {
    const d = await api('/api/trip');
    const st = d.status || {};
    const at = st.active_trip || {};
    const cfg = d.config || {};

    const isActive = st.state === 'active';
    setBadge(document.getElementById('trip-state-badge'),
      isActive ? 'TRIP ACTIVE' : 'IDLE (PARKED)',
      isActive ? 'badge-ok' : 'badge-info');

    document.getElementById('trip-id').textContent = at.trip_id || '--';
    document.getElementById('trip-dur').textContent = isActive
      ? `${fmtUptime(at.duration_sec)} (still ${fmtUptime(at.still_sec)})`
      : '--';
    document.getElementById('trip-dist').textContent = at.trip_id
      ? `${(at.distance_km || 0).toFixed(2)} km (${at.point_count || 0} pts)`
      : '--';
    document.getElementById('trip-max-spd').textContent = at.trip_id
      ? `${(at.max_speed_kmh || 0).toFixed(1)} km/h` : '--';
    document.getElementById('trip-peak-g').textContent = at.trip_id
      ? `${(at.peak_g || 0).toFixed(2)} g / P:${(at.max_pitch_deg || 0).toFixed(1)}° R:${(at.max_roll_deg || 0).toFixed(1)}°`
      : '--';
    document.getElementById('trip-completed').textContent = st.total_trips_completed || 0;

    document.getElementById('trip-q-count').textContent = st.queued_records || 0;
    document.getElementById('trip-q-bytes').textContent = fmtBytes(st.queue_bytes || 0);
    document.getElementById('trip-pushed').textContent = st.total_pushed_records || 0;
    document.getElementById('trip-push-stats').textContent = `${st.push_success_count || 0} / ${st.push_fail_count || 0}`;
    document.getElementById('trip-http-status').textContent = st.last_http_status ? `HTTP ${st.last_http_status}` : '--';
    document.getElementById('trip-last-err').textContent = st.last_push_error || 'None';

    if (populateForm || !tripFormLoaded) {
      document.getElementById('trip-cfg-enabled').checked = !!cfg.enabled;
      document.getElementById('trip-cfg-url').value = cfg.endpoint_url || '';
      document.getElementById('trip-cfg-apikey').value = cfg.api_key || '';
      document.getElementById('trip-cfg-devid').value = cfg.device_id || '';
      document.getElementById('trip-cfg-logint').value = cfg.log_interval_sec || 10;
      document.getElementById('trip-cfg-drift').value = cfg.gps_drift_radius_m || 35;
      document.getElementById('trip-cfg-timeout').value = ((cfg.trip_timeout_sec || 900) / 60).toFixed(1).replace(/\.0$/, '');
      document.getElementById('trip-cfg-gthr').value = (cfg.motion_g_threshold || 0.15).toFixed(2);
      document.getElementById('trip-cfg-tlsskip').checked = !!cfg.tls_skip_verify;
      tripFormLoaded = true;
    }
  }

  document.getElementById('trip-config-form').addEventListener('submit', async (e) => {
    e.preventDefault();
    const timeoutMin = parseFloat(document.getElementById('trip-cfg-timeout').value) || 20;
    const payload = {
      enabled: document.getElementById('trip-cfg-enabled').checked,
      endpoint_url: document.getElementById('trip-cfg-url').value.trim(),
      api_key: document.getElementById('trip-cfg-apikey').value.trim(),
      device_id: document.getElementById('trip-cfg-devid').value.trim(),
      log_interval_sec: parseInt(document.getElementById('trip-cfg-logint').value, 10) || 10,
      gps_drift_radius_m: parseInt(document.getElementById('trip-cfg-drift').value, 10) || 35,
      trip_timeout_sec: Math.round(timeoutMin * 60),
      motion_g_threshold: parseFloat(document.getElementById('trip-cfg-gthr').value) || 0.15,
      tls_skip_verify: document.getElementById('trip-cfg-tlsskip').checked,
    };
    try {
      await api('/api/trip/config', { method: 'POST', body: payload });
      showToast('Trip logger settings saved');
      loadTrip(true);
    } catch (err) {
      showToast('Failed to save trip settings: ' + err.message, true);
    }
  });

  async function tripAction(action, confirmMsg = null) {
    if (confirmMsg && !confirm(confirmMsg)) return;
    try {
      const r = await api('/api/trip/action', { method: 'POST', body: { action } });
      showToast(r.message || 'Done', !r.ok);
      setTimeout(() => loadTrip(false).catch(() => {}), 400);
    } catch (err) {
      showToast('Action failed: ' + err.message, true);
    }
  }

  document.getElementById('btn-trip-start').addEventListener('click', () => tripAction('start_trip'));
  document.getElementById('btn-trip-end').addEventListener('click', () => tripAction('end_trip'));
  document.getElementById('btn-trip-push').addEventListener('click', () => tripAction('push_now'));
  document.getElementById('btn-trip-clear').addEventListener('click', () =>
    tripAction('clear_queue', 'Delete all queued unsent trip records from LittleFS?'));

  /* -------------------- 7. Sleep & Wake-Up Test -------------------- */
  async function loadSleepTest() {
    const d = await api('/api/sleep_test');
    const badge = document.getElementById('st-phase-badge');
    const phaseMap = {
      idle: ['IDLE', 'badge-info'],
      sleeping: ['SLEEPING', 'badge-warn'],
      awake: ['AWAKE (ACTIVE)', 'badge-ok'],
    };
    const [lbl, cls] = phaseMap[d.phase] || [String(d.phase || '--').toUpperCase(), 'badge-info'];
    setBadge(badge, lbl, cls);

    document.getElementById('st-wakes').textContent = String(d.wake_count || 0);
    document.getElementById('st-cause').textContent = d.woken_by_mpu ? 'MPU-6050 EXT0 (GPIO21)' : 'Power-on / Reset';
    document.getElementById('st-wifi-off').textContent = d.wifi_off_triggered ? 'Yes' : 'No';
    document.getElementById('st-sleep-mode').value = d.light_sleep_pulse ? 'light_pulse' : 'deep_off';
    document.getElementById('st-note').textContent = d.status_note || '';
  }

  document.getElementById('st-sleep-mode').addEventListener('change', async (e) => {
    const lightPulse = e.target.value === 'light_pulse';
    try {
      const r = await api('/api/sleep_test', { method: 'POST', body: { action: 'config', light_sleep_pulse: lightPulse } });
      showToast(r.message || 'Sleep mode updated', !r.ok);
    } catch (err) {
      showToast('Failed to save sleep mode: ' + err.message, true);
    }
  });

  document.getElementById('btn-st-start').addEventListener('click', async () => {
    const lightPulse = document.getElementById('st-sleep-mode').value === 'light_pulse';
    const modeLabel = lightPulse ? 'Light Sleep (7s orange LED pulse)' : 'Deep Sleep (LED off)';
    if (!confirm(`Put ESP32-S3 into ${modeLabel} now? Your Wi-Fi connection to the Web UI will drop until you move the MPU-6050 to wake it.`)) return;
    try {
      const r = await api('/api/sleep_test', { method: 'POST', body: { action: 'start', light_sleep_pulse: lightPulse } });
      showToast(r.message || 'Entering sleep...', !r.ok);
    } catch (e) {
      showToast('Failed to start sleep test: ' + e.message, true);
    }
  });

  document.getElementById('btn-st-reset').addEventListener('click', async () => {
    try {
      const r = await api('/api/sleep_test', { method: 'POST', body: { action: 'reset' } });
      showToast(r.message || 'Reset');
      loadSleepTest().catch(() => {});
    } catch (e) {
      showToast('Reset failed: ' + e.message, true);
    }
  });

  async function loadImuConfig() {
    try {
      const d = await api('/api/imu/config');
      const dpsEl = document.getElementById('imu-cfg-gyro-dps');
      const secEl = document.getElementById('imu-cfg-gyro-sec');
      if (dpsEl && document.activeElement !== dpsEl && typeof d.gyro_wake_dps === 'number') {
        dpsEl.value = d.gyro_wake_dps.toFixed(2);
      }
      if (secEl && document.activeElement !== secEl && typeof d.gyro_wake_sec === 'number') {
        secEl.value = d.gyro_wake_sec;
      }
    } catch (_) {}
  }

  document.getElementById('btn-imu-cfg-save').addEventListener('click', async () => {
    try {
      const gyro_wake_dps = parseFloat(document.getElementById('imu-cfg-gyro-dps').value);
      const gyro_wake_sec = parseInt(document.getElementById('imu-cfg-gyro-sec').value, 10);
      const r = await api('/api/imu/config', {
        method: 'POST',
        body: { gyro_wake_dps, gyro_wake_sec },
      });
      document.getElementById('imu-cfg-gyro-dps').value = r.gyro_wake_dps.toFixed(2);
      document.getElementById('imu-cfg-gyro-sec').value = r.gyro_wake_sec;
      showToast(`Gyro wake saved: ${r.gyro_wake_dps.toFixed(2)} deg/s for ${r.gyro_wake_sec}s`);
    } catch (e) {
      showToast('Save failed: ' + e.message, true);
    }
  });

  /* -------------------- 9. Serial Logs (PSRAM) -------------------- */
  let logSeq = 0;
  let logRawText = '';
  const LOG_MAX_CLIENT_CHARS = 120000;

  function stripAnsi(s) {
    return s.replace(/\x1b\[[0-9;]*m/g, '');
  }

  function renderSerialLogs() {
    const outEl = document.getElementById('serial-log-output');
    const filter = (document.getElementById('logs-filter').value || '').trim().toLowerCase();
    const autoScroll = document.getElementById('logs-autoscroll').checked;

    let text = logRawText;
    if (filter) {
      text = logRawText
        .split('\n')
        .filter(line => line.toLowerCase().includes(filter))
        .join('\n');
    }
    outEl.textContent = text || (logRawText ? '(No lines match filter)' : '(Serial log buffer is empty)');
    if (autoScroll) {
      outEl.scrollTop = outEl.scrollHeight;
    }
  }

  async function loadSerialLogs(forceFull = false) {
    if (forceFull) {
      logSeq = 0;
      logRawText = '';
    }
    const res = await fetch('/api/logs?since=' + logSeq, {
      headers: { Authorization: authHeader },
      cache: 'no-store',
    });
    if (res.status === 401) {
      try { sessionStorage.removeItem(AUTH_KEY); } catch (_) {}
      window.location.replace('/login.html');
      return;
    }
    if (!res.ok) throw new Error('HTTP ' + res.status);

    const cap = parseInt(res.headers.get('X-Log-Capacity') || '0', 10);
    const used = parseInt(res.headers.get('X-Log-Used') || '0', 10);
    const total = parseInt(res.headers.get('X-Log-Total') || '0', 10);
    const truncated = res.headers.get('X-Log-Truncated') === '1';

    let chunk = stripAnsi(await res.text());

    if (truncated || forceFull) {
      // If we started mid-buffer after wraparound, drop partial first line for clean display
      if (truncated && chunk.includes('\n')) {
        const nl = chunk.indexOf('\n');
        chunk = chunk.slice(nl + 1);
      }
      logRawText = chunk;
    } else if (chunk.length > 0) {
      logRawText += chunk;
      if (logRawText.length > LOG_MAX_CLIENT_CHARS) {
        const cut = logRawText.length - LOG_MAX_CLIENT_CHARS;
        const nl = logRawText.indexOf('\n', cut);
        logRawText = nl >= 0 ? logRawText.slice(nl + 1) : logRawText.slice(cut);
      }
    }

    logSeq = total;
    const metaEl = document.getElementById('logs-meta');
    if (metaEl) {
      metaEl.textContent = `Buffer: ${fmtBytes(used)} / ${fmtBytes(cap)} (total logged: ${fmtBytes(total)}, PSRAM only)`;
    }
    renderSerialLogs();
  }

  document.getElementById('btn-logs-refresh').addEventListener('click', () => {
    loadSerialLogs(false).catch(e => showToast('Log fetch failed: ' + e.message, true));
  });

  document.getElementById('btn-logs-clear').addEventListener('click', async () => {
    try {
      await api('/api/logs/clear', { method: 'POST' });
      logRawText = '';
      renderSerialLogs();
      await loadSerialLogs(true);
      showToast('Serial log buffer cleared');
    } catch (e) {
      showToast('Clear failed: ' + e.message, true);
    }
  });

  document.getElementById('btn-logs-download').addEventListener('click', async () => {
    try {
      const res = await fetch('/api/logs/download', { headers: { Authorization: authHeader } });
      if (res.status === 401) {
        try { sessionStorage.removeItem(AUTH_KEY); } catch (_) {}
        window.location.replace('/login.html');
        return;
      }
      if (!res.ok) throw new Error('HTTP ' + res.status);
      const blob = await res.blob();
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url;
      a.download = 'esp32_serial.log';
      document.body.appendChild(a);
      a.click();
      a.remove();
      URL.revokeObjectURL(url);
    } catch (e) {
      showToast('Download failed: ' + e.message, true);
    }
  });

  document.getElementById('logs-filter').addEventListener('input', () => renderSerialLogs());

  /* -------------------- Polling Loop -------------------- */
  function refreshCurrentPage() {
    if (document.hidden) return;
    if (currentPage === 'overview') loadOverview().catch(() => {});
    else if (currentPage === 'network') loadNetwork().catch(() => {});
    else if (currentPage === 'modem') loadModemInfo().catch(() => {});
    else if (currentPage === 'sms') loadSms().catch(() => {});
    else if (currentPage === 'imu') {
      loadImuConfig();
      refreshImuLogStatus();
      if (document.getElementById('imu-live-toggle').checked) startImuStream();
      else pollImuOnce(false).catch(() => {});
    }
    else if (currentPage === 'location') loadLocation().catch(() => {});
    else if (currentPage === 'trip') loadTrip(false).catch(() => {});
    else if (currentPage === 'sleeptest') loadSleepTest().catch(() => {});
    else if (currentPage === 'logs') {
      if (document.getElementById('logs-autorefresh').checked) loadSerialLogs(false).catch(() => {});
    }
    else if (currentPage === 'settings') loadSettings().catch(() => {});
  }

  refreshCurrentPage();
  pollTimer = setInterval(() => {
    if (currentPage !== 'settings' && currentPage !== 'sms' && currentPage !== 'imu') refreshCurrentPage();
  }, 4000);
})();
