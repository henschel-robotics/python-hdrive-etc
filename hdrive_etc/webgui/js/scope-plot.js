/*
 * HDrive web GUI — full-rate scope (live plot)
 * =============================================
 * Data:   /api/scope-stream delivers every sample (80-byte records, see
 *         hdrive_etc/scope.py): 10 kHz burst (TxPDO 0x1A07: position, speed,
 *         Iq, Id, Iq demand) plus the PDO-rate channels once per bus cycle
 *         (NaN in between, lines bridge them). Firmware without 0x1A07: one
 *         sample per PDO. Fallback for older servers: 30 Hz telemetry.
 * Store:  ring of typed arrays (2^19 samples ≈ 52 s at 10 kHz).
 * View:   one lane per unit (shared time axis, synced crosshair), min/max
 *         decimation per pixel column so peaks never disappear; zoomed in
 *         far enough, every sample is drawn.
 * Tools:  hold / zoom (drag, wheel, shift+wheel = pan, double-click = reset),
 *         edge trigger (normal / single, pre-trigger), cursors A/B,
 *         statistics, CSV (visible range or whole buffer) and PNG export.
 *
 * Globals used by index.html: HScope, graphHeld.
 */
(function () {
    "use strict";

    // ------------------------------------------------------------------
    // Constants
    // ------------------------------------------------------------------
    var REC = 80;                 // record size (scope.py RECORD)
    var HDR = 24;                 // stream header size (scope.py STREAM_HEADER)
    var MAGIC = [0x48, 0x53, 0x43, 0x32];  // "HSC2"
    var NCH = 17;                 // store channels (record order after t)
    var CAP = 1 << 19;
    var DEG = Math.PI / 180;
    var SYNC_KEY = "hscope";
    var LANE_H = 112;
    var X_AXIS_H = 26;
    var Y_AXIS_W = 66;
    var FONT = "11px IBM Plex Sans, Segoe UI, system-ui, sans-serif";
    var FONT_LABEL = "600 11px IBM Plex Sans, Segoe UI, system-ui, sans-serif";

    // Chart chrome (dataviz reference ink on the white card surface).
    var INK = "#191919", INK2 = "#5d6670", GRID = "#e7e7e7", AXIS = "#c2c2c2";
    var DEMAND = "#3d4550";
    // Categorical slots (fixed order, validated adjacent pairs 1-2-3-4, 6-7).
    var C1 = "#257de0", C2 = "#f47230", C3 = "#00b894", C4 = "#f2a600",
        C5 = "#ee7fac", C6 = "#008a17", C7 = "#6a4ce2";

    // Store channel order = record order (ch[0] position is float64). CSV columns follow it.
    var STORE_COLS = [
        ["position_deg", 4], ["speed_deg_s", 3], ["ia_A", 5], ["ib_A", 5],
        ["torque_mNm", 2], ["vp_V", 3], ["vs_V", 3], ["speed_demand_deg_s", 3],
        ["pos_demand_deg", 4], ["torque_target", 2], ["statusword", 0],
        ["error_603F", 0], ["temperature_C", 2], ["din", 0],
        ["iq_A", 4], ["id_A", 4], ["iq_ref_A", 4]
    ];

    var GROUPS = [
        { id: "pos", label: "Position", unit: "°" },
        { id: "spd", label: "Speed", unit: "°/s" },
        { id: "trq", label: "Torque", unit: "mNm" },
        { id: "cur", label: "Current", unit: "mA" },
        { id: "volt", label: "Voltage", unit: "V" },
        { id: "temp", label: "Temp", unit: "°C" }
    ];

    var CHANNELS = [
        { key: "position", label: "Position", unit: "°", src: 0, group: "pos", color: C1, on: true },
        { key: "pos_demand", label: "Pos. demand", unit: "°", src: 8, group: "pos", demand: true },
        { key: "speed", label: "Speed", unit: "°/s", src: 1, group: "spd", color: C2, on: true },
        { key: "speed_demand", label: "Speed demand", unit: "°/s", src: 7, group: "spd", demand: true, on: true },
        { key: "torque", label: "Torque", unit: "mNm", src: 4, group: "trq", color: C3 },
        { key: "torque_target", label: "Torque target", unit: "mNm", src: 9, group: "trq", demand: true },
        { key: "iq", label: "Iq", unit: "mA", src: 14, k: 1000, group: "cur", color: C1, on: true },
        { key: "iq_ref", label: "Iq demand", unit: "mA", src: 16, k: 1000, group: "cur", demand: true, on: true },
        { key: "id", label: "Id", unit: "mA", src: 15, k: 1000, group: "cur", color: C2 },
        { key: "ia", label: "Phase A", unit: "mA", src: 2, k: 1000, group: "cur", color: C3 },
        { key: "ib", label: "Phase B", unit: "mA", src: 3, k: 1000, group: "cur", color: C4 },
        { key: "vp", label: "Vp", unit: "V", src: 5, group: "volt", color: C7 },
        { key: "vs", label: "Vs", unit: "V", src: 6, group: "volt", color: C6 },
        { key: "temperature", label: "PCB temp", unit: "°C", src: 12, group: "temp", color: C5 }
    ];
    CHANNELS.forEach(function (c) {
        if (!c.k) c.k = 1;
        if (c.demand) c.color = DEMAND;
    });

    // ------------------------------------------------------------------
    // Ring store
    // ------------------------------------------------------------------
    function Store(cap) {
        this.cap = cap;
        this.mask = cap - 1;
        this.head = 0;
        this.count = 0;
        this.t = new Float64Array(cap);
        this.ch = [new Float64Array(cap)];   // position: float32 would lose 0.01° at 10^5°
        for (var k = 1; k < NCH; k++) this.ch.push(new Float32Array(cap));
    }
    Store.prototype.idx = function (i) { return (this.head - this.count + i) & this.mask; };
    Store.prototype.time = function (i) { return this.t[(this.head - this.count + i) & this.mask]; };
    Store.prototype.firstT = function () { return this.count ? this.time(0) : NaN; };
    Store.prototype.lastT = function () { return this.count ? this.time(this.count - 1) : NaN; };
    /** First logical index with t >= x. */
    Store.prototype.lower = function (x) {
        var lo = 0, hi = this.count;
        while (lo < hi) {
            var mid = (lo + hi) >> 1;
            if (this.time(mid) < x) lo = mid + 1; else hi = mid;
        }
        return lo;
    };
    Store.prototype.nearest = function (x) {
        if (!this.count) return -1;
        var i = this.lower(x);
        if (i >= this.count) return this.count - 1;
        if (i > 0 && (x - this.time(i - 1)) < (this.time(i) - x)) return i - 1;
        return i;
    };
    Store.prototype.clear = function () { this.head = 0; this.count = 0; };
    Store.prototype.clone = function () {
        var s = Object.create(Store.prototype);
        s.cap = this.cap; s.mask = this.mask; s.head = this.head; s.count = this.count;
        s.t = new Float64Array(this.t);
        s.ch = this.ch.map(function (a) { return new a.constructor(a); });
        return s;
    };
    /** Copy of logical range [i0, i1) as a compact store. */
    Store.prototype.slice = function (i0, i1) {
        var n = Math.max(0, i1 - i0), cap = 1;
        while (cap < n + 1) cap <<= 1;
        var s = new Store(cap);
        for (var i = 0; i < n; i++) {
            var j = this.idx(i0 + i);
            s.t[i] = this.t[j];
            for (var k = 0; k < NCH; k++) s.ch[k][i] = this.ch[k][j];
        }
        s.head = n & s.mask;
        s.count = n;
        return s;
    };

    var live = new Store(CAP);
    var liveKind = null;          // "scope" (full rate) or "tel" (30 Hz fallback)

    // ------------------------------------------------------------------
    // State
    // ------------------------------------------------------------------
    var S = {
        win: 2.0,          // s
        held: false,
        snap: null,        // frozen store while held / trigger capture shown
        view: null,        // {x0, x1} in store time; null = follow live
        tOrigin: NaN,      // store time shown as 0 s
        cursorMode: false,
        curA: null, curB: null, nextCur: 0,
        hoverT: null,
        polePairs: 50
    };
    var trig = {
        mode: "off", ch: "speed", edge: "rise", level: 0, pre: 0.25,
        armed: false, pendingT: null, prev: NaN, prevT: NaN,
        shownT: null, captures: 0
    };
    var stream = {
        abort: null, ok: false, lastHdr: 0, rate: 0, lost: 0, fwTime: false,
        burst: false, expect: 0, gaps: 0
    };
    var lanes = [];
    var dirty = true, measDirty = true, lastRender = 0, lastMeas = 0, renderCost = 0;
    var excelFormat = false;

    window.graphHeld = false;

    function $(id) { return document.getElementById(id); }
    function chByKey(key) {
        for (var i = 0; i < CHANNELS.length; i++) if (CHANNELS[i].key === key) return CHANNELS[i];
        return null;
    }
    function src() { return S.snap || live; }

    // ------------------------------------------------------------------
    // Ingest
    // ------------------------------------------------------------------
    function writeSample(t) {
        // values already in live.ch[k][live.head]; Iq/Id are measured (burst)
        // or, without a burst, computed from the phase currents.
        var h = live.head, ch = live.ch;
        if (ch[14][h] !== ch[14][h]) {
            var pos = ch[0][h], ia = ch[2][h], ib = ch[3][h];
            var th = pos * DEG * S.polePairs, c = Math.cos(th), s = Math.sin(th);
            ch[14][h] = -ia * s + ib * c;
            ch[15][h] = ia * c + ib * s;
        }
        live.t[h] = t;
        live.head = (h + 1) & live.mask;
        if (live.count < live.cap) live.count++;
        if (!isFinite(S.tOrigin)) S.tOrigin = t;
        if (trig.mode !== "off") trigStep(t, h);
    }

    function resetLive() {
        live.clear();
        S.tOrigin = NaN;
        trig.prev = NaN;
        trig.pendingT = null;
    }

    function guardTime(t, kind) {
        // Different time bases must never share the store (host vs. browser
        // clock), and a restarted server ring makes the time jump back.
        if (kind !== liveKind) {
            if (live.count) resetLive();
            liveKind = kind;
        } else if (live.count && t < live.lastT() - 0.5) {
            resetLive();
        }
    }

    function ingestRecords(dv, off, n) {
        var ch = live.ch;
        for (var r = 0; r < n; r++) {
            var o = off + r * REC;
            var t = dv.getFloat64(o, true);
            guardTime(t, "scope");
            var h = live.head;
            ch[0][h] = dv.getFloat64(o + 8, true);
            for (var k = 1; k < NCH; k++) ch[k][h] = dv.getFloat32(o + 12 + 4 * k, true);
            writeSample(t);
        }
        if (n) { dirty = true; measDirty = true; }
    }

    /** 30 Hz fallback when the server has no scope stream. */
    function ingestTelemetry(b) {
        if (stream.ok) return;
        if (liveKind === "scope" && performance.now() - stream.lastHdr < 2500) return;
        var t = performance.now() / 1000;
        guardTime(t, "tel");
        var h = live.head, ch = live.ch;
        var v = [b[1], b[2], b[3], b[4], b[6], b[10], b[18], b[11], b[12] / 10,
                 b[13], b[15], b[7], b[8], b[14], NaN, NaN, NaN];
        for (var k = 0; k < NCH; k++) ch[k][h] = Number(v[k]);
        writeSample(t);
        stream.rate = 30;
        dirty = true; measDirty = true;
    }

    // ------------------------------------------------------------------
    // Trigger
    // ------------------------------------------------------------------
    function trigValue(h) {
        var c = chByKey(trig.ch);
        return c ? live.ch[c.src][h] * c.k : NaN;
    }

    function trigStep(t, h) {
        var v = trigValue(h);
        if (trig.pendingT !== null) {
            if (t >= trig.pendingT + (1 - trig.pre) * S.win) captureTrigger();
        } else if (trig.armed && isFinite(v) && isFinite(trig.prev)) {
            var L = trig.level, p = trig.prev;
            var hit = trig.edge === "rise" ? (p < L && v >= L) : (p > L && v <= L);
            if (hit) {
                var f = (v !== p) ? (L - p) / (v - p) : 0;
                trig.pendingT = trig.prevT + f * (t - trig.prevT);
                trig.armed = false;
            }
        }
        if (isFinite(v)) {      // PDO-rate channels are NaN between burst samples
            trig.prev = v;
            trig.prevT = t;
        }
    }

    function captureTrigger() {
        var tt = trig.pendingT;
        trig.pendingT = null;
        var x0 = tt - trig.pre * S.win, x1 = tt + (1 - trig.pre) * S.win;
        var margin = 0.5 * S.win;
        var i0 = live.lower(x0 - margin), i1 = live.lower(x1 + margin);
        S.snap = live.slice(i0, i1);
        S.view = { x0: x0, x1: x1 };
        trig.shownT = tt;
        trig.captures++;
        if (trig.mode === "single") {
            setHeld(true, true);
        } else {
            trig.armed = true;   // normal: re-arm, keep showing the last capture
        }
        dirty = true; measDirty = true;
        updateTrigUi();
    }

    function arm() {
        trig.pendingT = null;
        trig.prev = NaN;
        if (trig.mode === "off") return;
        trig.armed = true;
        if (S.held) {
            S.held = false;
            window.graphHeld = false;
        }
        S.snap = null;
        S.view = null;
        trig.shownT = null;
        dirty = true; measDirty = true;
        updateHoldUi();
        updateTrigUi();
    }

    // ------------------------------------------------------------------
    // Stream
    // ------------------------------------------------------------------
    function connect() {
        if (stream.abort) {
            try { stream.abort.abort(); } catch (e) { /* ignore */ }
        }
        var ac = new AbortController();
        stream.abort = ac;
        var backlog = live.count ? 0 : Math.min(30, Math.max(5, S.win * 2));
        var url = (window.host || "/") + "api/scope-stream?backlog=" + backlog;
        if (live.count && stream.expect > 0) url += "&after=" + (stream.expect - 1);
        run(url, ac);
    }

    async function run(url, ac) {
        var retry = true;
        try {
            var resp = await fetch(url, { signal: ac.signal });
            var ct = (resp.headers.get("Content-Type") || "");
            if (!resp.ok || ct.indexOf("octet-stream") < 0) {
                retry = false;          // old server or not connected: telemetry fallback
                stream.ok = false;
                updateStatus();
                return;
            }
            var reader = resp.body.getReader();
            var buf = new Uint8Array(1 << 16), len = 0;
            while (true) {
                var rd = await reader.read();
                if (rd.done) break;
                var v = rd.value;
                if (len + v.length > buf.length) {
                    var nb = new Uint8Array(Math.max(buf.length * 2, len + v.length));
                    nb.set(buf.subarray(0, len));
                    buf = nb;
                }
                buf.set(v, len);
                len += v.length;
                var pos = 0;
                var dv = new DataView(buf.buffer, buf.byteOffset, len);
                while (len - pos >= HDR) {
                    if (buf[pos] !== MAGIC[0] || buf[pos + 1] !== MAGIC[1] || buf[pos + 2] !== MAGIC[2] || buf[pos + 3] !== MAGIC[3]) {
                        pos++;          // resync on magic "HSC2"
                        continue;
                    }
                    var first = dv.getUint32(pos + 4, true);
                    var count = dv.getUint32(pos + 8, true);
                    var recSize = dv.getUint16(pos + 20, true);
                    if (recSize !== REC) { retry = false; throw new Error("scope record size " + recSize); }
                    var need = HDR + count * REC;
                    if (len - pos < need) break;
                    stream.lost = dv.getUint32(pos + 12, true);
                    stream.rate = dv.getFloat32(pos + 16, true);
                    var flags = dv.getUint16(pos + 22, true);
                    stream.fwTime = (flags & 1) !== 0;
                    stream.burst = (flags & 2) !== 0;
                    stream.ok = true;
                    stream.lastHdr = performance.now();
                    if (count) {
                        if (stream.expect && first > stream.expect) stream.gaps += first - stream.expect;
                        stream.expect = first + count;
                        ingestRecords(dv, pos + HDR, count);
                    }
                    pos += need;
                }
                if (pos) {
                    buf.copyWithin(0, pos, len);
                    len -= pos;
                }
            }
        } catch (e) {
            if (e && e.name === "AbortError") retry = false;
        } finally {
            if (stream.abort === ac) stream.abort = null;
        }
        stream.ok = false;
        updateStatus();
        // Follow the telemetry stream's lifetime (index.html owns connect/disconnect).
        if (retry && window._telemetryAbort) setTimeout(function () {
            if (!stream.abort && window._telemetryAbort) connect();
        }, 1000);
    }

    // ------------------------------------------------------------------
    // View helpers
    // ------------------------------------------------------------------
    function currentView() {
        var s = src();
        if (S.view) return S.view;
        var x1 = s.lastT();
        if (!isFinite(x1)) return { x0: 0, x1: S.win };
        return { x0: x1 - S.win, x1: x1 };
    }

    function setView(x0, x1, hold) {
        if (!(x1 > x0)) return;
        if (hold && !S.held) setHeld(true);
        S.view = { x0: x0, x1: x1 };
        dirty = true; measDirty = true;
        updateHoldUi();
    }

    function setHeld(on, keepView) {
        on = !!on;
        if (on === S.held) return;
        S.held = on;
        window.graphHeld = on;
        if (on) {
            var v = currentView();
            if (!S.snap) S.snap = live.clone();
            if (!keepView || !S.view) S.view = { x0: v.x0, x1: v.x1 };
            trig.armed = false;
            trig.pendingT = null;
        } else {
            S.snap = null;
            S.view = null;
            trig.shownT = null;
            if (trig.mode !== "off") { trig.armed = true; trig.prev = NaN; }
        }
        dirty = true; measDirty = true;
        updateHoldUi();
        updateTrigUi();
    }

    function resetZoom() {
        if (trig.shownT !== null && S.snap) {
            S.view = { x0: trig.shownT - trig.pre * S.win, x1: trig.shownT + (1 - trig.pre) * S.win };
        } else if (S.held && S.snap) {
            var x1 = S.snap.lastT();
            S.view = { x0: x1 - S.win, x1: x1 };
        } else {
            S.view = null;
        }
        dirty = true; measDirty = true;
        updateHoldUi();
    }

    function clearAll() {
        live.clear();
        liveKind = null;
        S.snap = null; S.view = null; S.held = false; S.tOrigin = NaN;
        S.curA = S.curB = null; S.nextCur = 0;
        window.graphHeld = false;
        trig.pendingT = null; trig.shownT = null; trig.prev = NaN;
        trig.armed = trig.mode !== "off";
        stream.gaps = 0;
        dirty = true; measDirty = true;
        updateHoldUi();
        updateTrigUi();
    }

    // ------------------------------------------------------------------
    // Decimation (min/max per pixel column)
    // ------------------------------------------------------------------
    function decimate(s, x0, x1, px, chans) {
        var nc = chans.length, out = [[]], k;
        for (k = 0; k < nc; k++) out.push([]);
        if (!s.count) return out;
        var i0 = Math.max(0, s.lower(x0) - 1);
        var i1 = Math.min(s.count, s.lower(x1) + 1);
        var n = i1 - i0, xs = out[0], org = S.tOrigin, i, j, v;
        var arrs = chans.map(function (c) { return s.ch[c.src]; });
        var ks = chans.map(function (c) { return c.k; });
        if (n <= px * 2) {
            for (i = i0; i < i1; i++) {
                j = s.idx(i);
                xs.push(s.t[j] - org);
                for (k = 0; k < nc; k++) {
                    v = arrs[k][j];
                    out[k + 1].push(v === v ? v * ks[k] : null);
                }
            }
            return out;
        }
        var dx = (x1 - x0) / px;
        var mn = new Float64Array(nc), mx = new Float64Array(nc);
        var mni = new Int32Array(nc), mxi = new Int32Array(nc);
        var bucket = -1, bFirstT = 0, bLastT = 0, any = false;
        function flush() {
            if (!any) return;
            xs.push(bFirstT - org, bLastT - org);
            for (var q = 0; q < nc; q++) {
                var a = mn[q], b = mx[q];
                if (a === Infinity) { out[q + 1].push(null, null); continue; }
                if (mni[q] <= mxi[q]) out[q + 1].push(a * ks[q], b * ks[q]);
                else out[q + 1].push(b * ks[q], a * ks[q]);
            }
        }
        for (i = i0; i < i1; i++) {
            j = s.idx(i);
            var t = s.t[j];
            var b = Math.floor((t - x0) / dx);
            if (b !== bucket) {
                flush();
                bucket = b; bFirstT = t; any = true;
                for (k = 0; k < nc; k++) { mn[k] = Infinity; mx[k] = -Infinity; }
            }
            bLastT = t;
            for (k = 0; k < nc; k++) {
                v = arrs[k][j];
                if (v !== v) continue;
                if (v < mn[k]) { mn[k] = v; mni[k] = i; }
                if (v > mx[k]) { mx[k] = v; mxi[k] = i; }
            }
        }
        flush();
        return out;
    }

    // ------------------------------------------------------------------
    // Lanes (uPlot instances)
    // ------------------------------------------------------------------
    function visibleGroups() {
        return GROUPS.map(function (g) {
            return { g: g, chans: CHANNELS.filter(function (c) { return c.on && c.group === g.id; }) };
        }).filter(function (x) { return x.chans.length; });
    }

    function hostWidth() {
        var h = $("div_g");
        return Math.max(320, (h && h.clientWidth) || 720);
    }

    function fmtTick(v, incr) {
        var d = Math.max(0, Math.min(6, -Math.floor(Math.log10(incr || 1) + 1e-9)));
        return v.toFixed(d);
    }

    function yRange(u, min, max) {
        if (!isFinite(min) || !isFinite(max)) return [-1, 1];
        if (min === max) { var a = Math.abs(min) * 0.05 || 1; return [min - a, max + a]; }
        var pad = (max - min) * 0.08;
        return [min - pad, max + pad];
    }

    function buildLanes() {
        var host = $("div_g");
        if (!host || typeof uPlot === "undefined") return;
        lanes.forEach(function (l) { try { l.u.destroy(); } catch (e) { /* ignore */ } });
        lanes = [];
        host.innerHTML = "";
        var groups = visibleGroups();
        if (!groups.length) {
            var empty = document.createElement("div");
            empty.className = "scope-empty";
            empty.textContent = "No channel selected — pick channels above.";
            host.appendChild(empty);
            return;
        }
        var w = hostWidth();
        groups.forEach(function (gc, li) {
            var last = li === groups.length - 1;
            var el = document.createElement("div");
            el.className = "scope-lane";
            host.appendChild(el);
            var series = [{}];
            gc.chans.forEach(function (c) {
                series.push({
                    label: c.label,
                    stroke: c.color,
                    width: c.demand ? 1.25 : 1.5,
                    dash: c.demand ? [5, 4] : undefined,
                    points: { show: false },
                    spanGaps: true     // PDO-rate channels are NaN between burst samples
                });
            });
            var lane = { g: gc.g, chans: gc.chans, el: el, u: null };
            var opts = {
                width: w,
                height: LANE_H + (last ? X_AXIS_H : 0),
                pxAlign: false,
                legend: { show: false },
                cursor: {
                    y: false,
                    sync: { key: SYNC_KEY, setSeries: false },
                    drag: { x: true, y: false, setScale: false, dist: 5 },
                    points: { show: false }
                },
                scales: {
                    x: {
                        time: false, auto: false,
                        range: function () {
                            var v = currentView();
                            return [v.x0 - S.tOrigin, v.x1 - S.tOrigin];
                        }
                    },
                    y: { auto: true, range: yRange }
                },
                axes: [
                    {
                        stroke: INK2, font: FONT, size: last ? X_AXIS_H : 4, gap: 4,
                        grid: { stroke: GRID, width: 1 },
                        ticks: { stroke: AXIS, width: 1, size: last ? 4 : 0 },
                        values: last
                            ? function (u, vals, ax, space, incr) { return vals.map(function (v) { return fmtTick(v, incr) + " s"; }); }
                            : function (u, vals) { return vals.map(function () { return ""; }); }
                    },
                    {
                        stroke: INK2, font: FONT, size: Y_AXIS_W, gap: 4,
                        label: gc.g.label + " (" + gc.g.unit + ")",
                        values: function (u, vals, ax, space, incr) { return vals.map(function (v) { return fmtTick(v, incr); }); },
                        labelFont: FONT_LABEL, labelSize: 16, labelGap: 2,
                        grid: { stroke: GRID, width: 1 },
                        ticks: { stroke: AXIS, width: 1, size: 3 }
                    }
                ],
                series: series,
                hooks: {
                    setSelect: [onSelect],
                    setCursor: [onCursor],
                    draw: [drawOverlay]
                }
            };
            lane.u = new uPlot(opts, [[]].concat(gc.chans.map(function () { return []; })), el);
            lane.u._lane = lane;
            attachPointer(lane);
            lanes.push(lane);
        });
        dirty = true;
        render(true);
    }

    function onSelect(u) {
        var sel = u.select;
        if (sel.width < 5) return;
        var a = u.posToVal(sel.left, "x") + S.tOrigin;
        var b = u.posToVal(sel.left + sel.width, "x") + S.tOrigin;
        lanes.forEach(function (l) { l.u.setSelect({ left: 0, top: 0, width: 0, height: 0 }, false); });
        S._dragged = true;
        setView(Math.min(a, b), Math.max(a, b), true);
    }

    var hoverPending = false;
    function onCursor(u) {
        var left = u.cursor.left;
        S.hoverT = (left == null || left < 0) ? null : u.posToVal(left, "x") + S.tOrigin;
        if (!hoverPending) {
            hoverPending = true;
            requestAnimationFrame(function () { hoverPending = false; updateMeasHover(); });
        }
    }

    function attachPointer(lane) {
        var u = lane.u, over = u.over, downX = 0;
        over.addEventListener("mousedown", function (e) { downX = e.clientX; S._dragged = false; });
        over.addEventListener("mouseup", function (e) {
            if (Math.abs(e.clientX - downX) > 3 || S._dragged) return;
            if (!S.cursorMode) return;
            var rect = over.getBoundingClientRect();
            var t = u.posToVal(e.clientX - rect.left, "x") + S.tOrigin;
            if (e.shiftKey || S.nextCur === 1) { S.curB = t; S.nextCur = 0; }
            else { S.curA = t; S.nextCur = 1; }
            dirty = true; measDirty = true;
        });
        over.addEventListener("dblclick", function (e) { e.preventDefault(); resetZoom(); });
        over.addEventListener("wheel", function (e) {
            e.preventDefault();
            var v = currentView(), span = v.x1 - v.x0;
            var rect = over.getBoundingClientRect();
            var frac = Math.min(1, Math.max(0, (e.clientX - rect.left) / rect.width));
            var dir = (e.deltaY || e.deltaX) > 0 ? 1 : -1;
            if (e.shiftKey) {
                var sh = dir * span * 0.15;
                setView(v.x0 + sh, v.x1 + sh, true);
            } else {
                var f = dir > 0 ? 1.25 : 0.8;
                var ns = Math.max(span * f, 2e-4);
                var c = v.x0 + frac * span;
                setView(c - frac * ns, c + (1 - frac) * ns, true);
            }
        }, { passive: false });
    }

    function vline(u, t, color, dash, label) {
        if (t == null || !isFinite(t)) return;
        var x = u.valToPos(t - S.tOrigin, "x", true);
        var bb = u.bbox;
        if (x < bb.left || x > bb.left + bb.width) return;
        var ctx = u.ctx, dpr = window.devicePixelRatio || 1;
        ctx.save();
        ctx.strokeStyle = color;
        ctx.lineWidth = 1 * dpr;
        if (dash) ctx.setLineDash([4 * dpr, 3 * dpr]);
        ctx.beginPath();
        ctx.moveTo(Math.round(x) + 0.5, bb.top);
        ctx.lineTo(Math.round(x) + 0.5, bb.top + bb.height);
        ctx.stroke();
        if (label) {
            ctx.setLineDash([]);
            ctx.font = (10 * dpr) + "px IBM Plex Sans, system-ui, sans-serif";
            var w = ctx.measureText(label).width + 6 * dpr;
            ctx.fillStyle = color;
            ctx.fillRect(Math.round(x) - w / 2, bb.top, w, 13 * dpr);
            ctx.fillStyle = "#ffffff";
            ctx.textAlign = "center";
            ctx.textBaseline = "top";
            ctx.fillText(label, Math.round(x), bb.top + 1.5 * dpr);
        }
        ctx.restore();
    }

    function drawOverlay(u) {
        var lane = u._lane;
        if (trig.shownT !== null) vline(u, trig.shownT, "#0a63c2", true, null);
        if (lane && trig.mode !== "off") {
            var c = chByKey(trig.ch);
            if (c && c.on && c.group === lane.g.id) {
                var y = u.valToPos(trig.level, "y", true), bb = u.bbox;
                if (y >= bb.top && y <= bb.top + bb.height) {
                    var ctx = u.ctx, dpr = window.devicePixelRatio || 1;
                    ctx.save();
                    ctx.strokeStyle = "#0a63c2";
                    ctx.lineWidth = dpr;
                    ctx.setLineDash([2 * dpr, 3 * dpr]);
                    ctx.beginPath();
                    ctx.moveTo(bb.left, Math.round(y) + 0.5);
                    ctx.lineTo(bb.left + bb.width, Math.round(y) + 0.5);
                    ctx.stroke();
                    ctx.restore();
                }
            }
        }
        var first = lanes.length && lanes[0].u === u;
        vline(u, S.curA, INK, false, first ? "A" : null);
        vline(u, S.curB, INK, true, first ? "B" : null);
    }

    // ------------------------------------------------------------------
    // Render loop
    // ------------------------------------------------------------------
    function graphVisible() {
        var gc = $("graphContainer");
        return !!gc && gc.style.display !== "none" && !document.hidden;
    }

    function render(force) {
        if (!lanes.length) return;
        var t0 = performance.now();
        var s = src(), v = currentView();
        var px = Math.max(100, Math.round(lanes[0].u.bbox.width / (window.devicePixelRatio || 1)));
        for (var i = 0; i < lanes.length; i++) {
            var l = lanes[i];
            l.u.setData(decimate(s, v.x0, v.x1, px, l.chans), true);
        }
        dirty = false;
        renderCost = 0.8 * renderCost + 0.2 * (performance.now() - t0);
    }

    function loop(now) {
        requestAnimationFrame(loop);
        if (performance.now() - stream.lastHdr > 2500 && stream.ok) { stream.ok = false; }
        if (!graphVisible()) return;
        // long windows at 10 kHz: keep the page responsive (≤ ~25 % CPU for drawing)
        if (dirty && (now - lastRender) >= Math.max(33, 4 * renderCost)) {
            lastRender = now;
            render();
        }
        if ((now - lastMeas) >= (S.held ? 100 : 250) && measDirty) {
            lastMeas = now;
            measDirty = false;
            updateMeas();
            updateStatus();
        }
    }

    // ------------------------------------------------------------------
    // Measurements
    // ------------------------------------------------------------------
    function fmtNum(v) {
        if (v == null || !isFinite(v)) return "—";
        var a = Math.abs(v);
        if (a >= 10000) return v.toFixed(0);
        if (a >= 1000) return v.toFixed(1);
        if (a >= 100) return v.toFixed(2);
        if (a >= 1) return v.toFixed(3);
        if (a === 0) return "0";
        return v.toPrecision(3);
    }
    function fmtTime(dt) {
        if (dt == null || !isFinite(dt)) return "—";
        var a = Math.abs(dt);
        if (a < 1e-3) return (dt * 1e6).toFixed(0) + " µs";
        if (a < 1) return (dt * 1e3).toFixed(a < 0.01 ? 3 : 2) + " ms";
        return dt.toFixed(4) + " s";
    }

    function sampleAt(s, t, c) {
        if (t == null || !s.count) return null;
        var i = s.nearest(t);
        if (i < 0) return null;
        var a = s.ch[c.src], v = a[s.idx(i)];
        // PDO-rate channels hold a value on every ~10th burst sample only:
        // take the nearest one that has a value.
        for (var d = 1; v !== v && d <= 32; d++) {
            if (i - d >= 0 && a[s.idx(i - d)] === a[s.idx(i - d)]) { v = a[s.idx(i - d)]; break; }
            if (i + d < s.count && a[s.idx(i + d)] === a[s.idx(i + d)]) { v = a[s.idx(i + d)]; break; }
        }
        return v === v ? v * c.k : null;
    }

    function statsRange() {
        var v = currentView();
        if (S.curA != null && S.curB != null) {
            return { x0: Math.min(S.curA, S.curB), x1: Math.max(S.curA, S.curB), label: "A–B" };
        }
        return { x0: v.x0, x1: v.x1, label: "visible" };
    }

    function updateMeas() {
        var tbl = $("scopeMeas");
        if (!tbl) return;
        var s = src(), r = statsRange();
        var i0 = s.lower(r.x0), i1 = s.lower(r.x1), n = Math.max(0, i1 - i0);
        var chans = CHANNELS.filter(function (c) { return c.on; });
        var rows = [];
        chans.forEach(function (c) {
            var a = s.ch[c.src], mn = Infinity, mx = -Infinity, sum = 0, sq = 0, cnt = 0;
            for (var i = i0; i < i1; i++) {
                var v = a[s.idx(i)];
                if (v !== v) continue;
                if (v < mn) mn = v;
                if (v > mx) mx = v;
                sum += v; sq += v * v; cnt++;
            }
            var k = c.k;
            var va = sampleAt(s, S.curA, c), vb = sampleAt(s, S.curB, c);
            rows.push({
                c: c,
                a: va, b: vb, d: (va != null && vb != null) ? vb - va : null,
                min: cnt ? mn * k : null, max: cnt ? mx * k : null,
                mean: cnt ? sum / cnt * k : null,
                rms: cnt ? Math.sqrt(sq / cnt) * Math.abs(k) : null,
                pp: cnt ? (mx - mn) * Math.abs(k) : null
            });
        });
        tbl._rows = rows;
        // header
        var dt = (S.curA != null && S.curB != null) ? S.curB - S.curA : null;
        var head = tbl.tHead || tbl.createTHead();
        head.innerHTML = "";
        var hr = head.insertRow();
        var hcells = [
            ["Channel", ""], ["Cursor", "js-hover-t"],
            ["A", S.curA != null ? fmtTime(S.curA - S.tOrigin) : ""],
            ["B", S.curB != null ? fmtTime(S.curB - S.tOrigin) : ""],
            ["B − A", dt != null ? fmtTime(dt) + (dt ? "\n" + fmtNum(1 / Math.abs(dt)) + " Hz" : "") : ""],
            ["Min", ""], ["Max", ""], ["Mean", ""], ["RMS", ""], ["P-P", ""]
        ];
        hcells.forEach(function (hc, i) {
            var th = document.createElement("th");
            var t1 = document.createElement("span");
            t1.textContent = hc[0];
            th.appendChild(t1);
            if (i === 1) {
                var sub = document.createElement("small");
                sub.className = "js-hover-t";
                th.appendChild(sub);
            } else if (hc[1]) {
                var sub2 = document.createElement("small");
                sub2.textContent = hc[1];
                th.appendChild(sub2);
            }
            hr.appendChild(th);
        });
        var body = tbl.tBodies[0] || tbl.createTBody();
        body.innerHTML = "";
        rows.forEach(function (row) {
            var tr = body.insertRow();
            var td0 = tr.insertCell();
            var key = document.createElement("i");
            key.className = "scope-key" + (row.c.demand ? " is-dash" : "");
            key.style.borderColor = row.c.color;
            td0.appendChild(key);
            td0.appendChild(document.createTextNode(row.c.label + " "));
            var u = document.createElement("small");
            u.textContent = row.c.unit;
            td0.appendChild(u);
            var hv = tr.insertCell();
            hv.className = "js-hover-v";
            [row.a, row.b, row.d, row.min, row.max, row.mean, row.rms, row.pp].forEach(function (v) {
                tr.insertCell().textContent = fmtNum(v);
            });
        });
        var cap = $("scopeMeasRange");
        if (cap) {
            var span = r.x1 - r.x0;
            cap.textContent = "Statistics over " + r.label + " range: " + fmtTime(span) + " · " + n.toLocaleString("en-US") + " samples";
        }
        updateMeasHover();
    }

    function updateMeasHover() {
        var tbl = $("scopeMeas");
        if (!tbl || !tbl._rows) return;
        var s = src();
        var ht = tbl.querySelector(".js-hover-t");
        if (ht) ht.textContent = S.hoverT != null ? fmtTime(S.hoverT - S.tOrigin) : "";
        var cells = tbl.querySelectorAll(".js-hover-v");
        tbl._rows.forEach(function (row, i) {
            if (cells[i]) cells[i].textContent = fmtNum(sampleAt(s, S.hoverT, row.c));
        });
    }

    // ------------------------------------------------------------------
    // Status / UI sync
    // ------------------------------------------------------------------
    function updateStatus() {
        var el = $("scopeStatus");
        if (!el) return;
        var s = live, parts = [];
        if (stream.ok) {
            parts.push((stream.rate >= 1000 ? (stream.rate / 1000).toFixed(2) + " kS/s" : Math.round(stream.rate) + " S/s") +
                       (stream.burst ? " · 10 kHz burst" : " full rate"));
            parts.push(stream.fwTime ? "drive clock" : "host clock");
            var lost = stream.lost + stream.gaps;
            parts.push(lost ? lost.toLocaleString("en-US") + " lost" : "no loss");
        } else if (s.count) {
            parts.push("30 Hz snapshots (server without scope stream)");
        } else {
            parts.push("no data");
        }
        var span = s.count ? s.lastT() - s.firstT() : 0;
        var full = stream.rate > 0 ? s.cap / stream.rate : 0;
        parts.push("buffer " + span.toFixed(1) + (full ? " / " + full.toFixed(0) : "") + " s");
        el.textContent = parts.join(" · ");
        el.classList.toggle("is-lost", stream.ok && (stream.lost + stream.gaps) > 0);
    }

    function updateHoldUi() {
        var btn = $("graphHoldBtn");
        if (btn) {
            btn.textContent = S.held ? "Run" : "Hold";
            btn.classList.toggle("is-held", S.held);
            btn.setAttribute("aria-pressed", S.held ? "true" : "false");
        }
        var hint = $("graphHoldHint");
        if (hint) {
            var t;
            if (S.held) t = S.view ? "Held · drag/wheel to zoom, double-click resets" : "Held";
            else if (trig.mode !== "off" && trig.shownT !== null) t = "Last trigger · drag to zoom";
            else t = "Live · drag to zoom";
            hint.textContent = t;
        }
    }

    function updateTrigUi() {
        var st = $("scopeTrigState");
        if (st) {
            var t = "", cls = "";
            if (trig.mode === "off") t = "";
            else if (trig.pendingT !== null) { t = "Triggered…"; cls = "is-run"; }
            else if (trig.armed) { t = trig.captures ? "Armed · " + trig.captures + "×" : "Armed"; cls = "is-armed"; }
            else if (trig.shownT !== null) { t = "Captured"; cls = "is-done"; }
            else t = "Stopped";
            st.textContent = t;
            st.className = "scope-trig-state " + cls;
        }
        var unit = $("scopeTrigUnit");
        var c = chByKey(trig.ch);
        if (unit) unit.textContent = c ? c.unit : "";
        var dis = trig.mode === "off";
        var armBtn = $("scopeArmBtn");
        if (armBtn) armBtn.disabled = dis;   // channel/level stay editable while off
        var box = $("scopeTrigBox");
        if (box) box.classList.toggle("is-off", dis);
    }

    function buildChips() {
        var host = $("scopeChips");
        if (!host) return;
        host.innerHTML = "";
        GROUPS.forEach(function (g) {
            var grp = document.createElement("span");
            grp.className = "scope-chip-group";
            var lab = document.createElement("span");
            lab.className = "scope-chip-glabel";
            lab.textContent = g.label;
            grp.appendChild(lab);
            CHANNELS.filter(function (c) { return c.group === g.id; }).forEach(function (c) {
                var b = document.createElement("button");
                b.type = "button";
                b.className = "scope-chip" + (c.on ? " is-on" : "");
                b.setAttribute("aria-pressed", c.on ? "true" : "false");
                b.title = (c.on ? "Hide " : "Show ") + c.label + " (" + c.unit + ")";
                var key = document.createElement("i");
                key.className = "scope-key" + (c.demand ? " is-dash" : "");
                key.style.borderColor = c.color;
                b.appendChild(key);
                b.appendChild(document.createTextNode(c.label));
                b.addEventListener("click", function () {
                    c.on = !c.on;
                    savePrefs();
                    buildChips();
                    buildLanes();
                    measDirty = true;
                });
                grp.appendChild(b);
            });
            host.appendChild(grp);
        });
    }

    function buildTrigChannelOptions() {
        var sel = $("scopeTrigCh");
        if (!sel) return;
        sel.innerHTML = "";
        CHANNELS.forEach(function (c) {
            var o = document.createElement("option");
            o.value = c.key;
            o.textContent = c.label;
            sel.appendChild(o);
        });
        sel.value = trig.ch;
    }

    // ------------------------------------------------------------------
    // Export
    // ------------------------------------------------------------------
    function stamp() {
        var d = new Date();
        function p(n) { return (n < 10 ? "0" : "") + n; }
        return d.getFullYear() + p(d.getMonth() + 1) + p(d.getDate()) + "-" + p(d.getHours()) + p(d.getMinutes()) + p(d.getSeconds());
    }

    function download(blob, name) {
        var a = document.createElement("a");
        a.href = URL.createObjectURL(blob);
        a.download = name;
        document.body.appendChild(a);
        a.click();
        setTimeout(function () { URL.revokeObjectURL(a.href); a.remove(); }, 1000);
    }

    function exportCsv(range) {
        var s = src();
        if (!s.count) { flash("Nothing to export yet."); return; }
        var i0 = 0, i1 = s.count;
        if (range === "visible") {
            var v = currentView();
            i0 = s.lower(v.x0);
            i1 = s.lower(v.x1 + 1e-9);
        } else if (range === "ab") {
            if (S.curA == null || S.curB == null) { flash("Set cursors A and B first."); return; }
            i0 = s.lower(Math.min(S.curA, S.curB));
            i1 = s.lower(Math.max(S.curA, S.curB) + 1e-9);
        }
        if (i1 <= i0) { flash("No samples in range."); return; }
        var sep = excelFormat ? ";" : ",";
        var head = ["time_s"].concat(STORE_COLS.map(function (c) { return c[0]; })).join(sep) + "\r\n";
        var chunks = [head], rows = [], t0 = s.time(i0);
        for (var i = i0; i < i1; i++) {
            var j = s.idx(i);
            var parts = [(s.t[j] - t0).toFixed(6)];
            for (var k = 0; k < NCH; k++) {
                var v2 = s.ch[k][j];
                parts.push(v2 === v2 ? v2.toFixed(STORE_COLS[k][1]) : "");
            }
            var line = parts.join(sep);
            if (excelFormat) line = line.replace(/\./g, ",");
            rows.push(line);
            if (rows.length >= 5000) { chunks.push(rows.join("\r\n") + "\r\n"); rows = []; }
        }
        if (rows.length) chunks.push(rows.join("\r\n") + "\r\n");
        download(new Blob(chunks, { type: "text/csv;charset=utf-8" }), "hdrive-scope-" + stamp() + ".csv");
        flash("CSV: " + (i1 - i0).toLocaleString("en-US") + " samples exported.");
    }

    function exportServerCsv() {
        var secs = Math.max(1, Math.min(120, Math.ceil(S.win)));
        var url = (window.host || "/") + "api/scope.csv?seconds=" + Math.max(secs, 10) + "&pp=" + S.polePairs + (excelFormat ? "&excel=1" : "");
        var a = document.createElement("a");
        a.href = url;
        a.download = "";
        document.body.appendChild(a);
        a.click();
        a.remove();
    }

    function exportPng() {
        if (!lanes.length) return;
        render(true);
        var dpr = window.devicePixelRatio || 1;
        var w = lanes[0].u.ctx.canvas.width;
        var headH = Math.round(30 * dpr);
        var h = headH;
        lanes.forEach(function (l) { h += l.u.ctx.canvas.height; });
        var cv = document.createElement("canvas");
        cv.width = w; cv.height = h;
        var ctx = cv.getContext("2d");
        ctx.fillStyle = "#ffffff";
        ctx.fillRect(0, 0, w, h);
        ctx.fillStyle = INK;
        ctx.font = "600 " + (13 * dpr) + "px IBM Plex Sans, system-ui, sans-serif";
        ctx.textBaseline = "middle";
        ctx.fillText("HDrive scope · " + new Date().toLocaleString(), 8 * dpr, headH / 2);
        var x = w - 8 * dpr;
        ctx.textAlign = "right";
        ctx.font = (11 * dpr) + "px IBM Plex Sans, system-ui, sans-serif";
        var on = CHANNELS.filter(function (c) { return c.on; }).slice().reverse();
        on.forEach(function (c) {
            var tw = ctx.measureText(c.label).width;
            ctx.fillStyle = INK2;
            ctx.fillText(c.label, x, headH / 2);
            x -= tw + 6 * dpr;
            ctx.strokeStyle = c.color;
            ctx.lineWidth = 2 * dpr;
            ctx.setLineDash(c.demand ? [4 * dpr, 3 * dpr] : []);
            ctx.beginPath();
            ctx.moveTo(x - 14 * dpr, headH / 2);
            ctx.lineTo(x, headH / 2);
            ctx.stroke();
            x -= 24 * dpr;
        });
        var y = headH;
        lanes.forEach(function (l) {
            ctx.drawImage(l.u.ctx.canvas, 0, y);
            y += l.u.ctx.canvas.height;
        });
        cv.toBlob(function (b) { if (b) download(b, "hdrive-scope-" + stamp() + ".png"); }, "image/png");
    }

    function flash(msg) {
        if (typeof window.guiToast === "function") { window.guiToast(msg, "info"); return; }
        var el = $("scopeStatus");
        if (el) { el.textContent = msg; setTimeout(updateStatus, 2500); }
    }

    // ------------------------------------------------------------------
    // Preferences
    // ------------------------------------------------------------------
    function savePrefs() {
        try {
            localStorage.setItem("hscope.v1", JSON.stringify({
                on: CHANNELS.filter(function (c) { return c.on; }).map(function (c) { return c.key; }),
                known: CHANNELS.map(function (c) { return c.key; }),
                win: S.win, excel: excelFormat,
                trig: { ch: trig.ch, edge: trig.edge, level: trig.level, pre: trig.pre }
            }));
        } catch (e) { /* ignore */ }
    }
    function loadPrefs() {
        try {
            var p = JSON.parse(localStorage.getItem("hscope.v1") || "null");
            if (!p) return;
            // channels added after the prefs were saved keep their default
            var known = Array.isArray(p.known) ? p.known : null;
            if (Array.isArray(p.on)) CHANNELS.forEach(function (c) {
                if (known ? known.indexOf(c.key) >= 0 : c.key !== "iq_ref") c.on = p.on.indexOf(c.key) >= 0;
            });
            if (p.win > 0) S.win = p.win;
            excelFormat = !!p.excel;
            if (p.trig) {
                if (chByKey(p.trig.ch)) trig.ch = p.trig.ch;
                if (p.trig.edge === "fall" || p.trig.edge === "rise") trig.edge = p.trig.edge;
                if (isFinite(p.trig.level)) trig.level = Number(p.trig.level);
                if (p.trig.pre > 0 && p.trig.pre < 1) trig.pre = Number(p.trig.pre);
            }
        } catch (e) { /* ignore */ }
    }

    // ------------------------------------------------------------------
    // Wiring
    // ------------------------------------------------------------------
    function on(id, ev, fn) { var e = $(id); if (e) e.addEventListener(ev, fn); }

    function init() {
        if (init.done) { buildLanes(); return; }
        init.done = true;
        if (typeof window.MOTOR_POLE_PAIRS === "number") S.polePairs = window.MOTOR_POLE_PAIRS;
        loadPrefs();
        buildChips();
        buildTrigChannelOptions();
        var win = $("scopeWin");
        if (win) {
            win.value = String(S.win);
            if (win.value !== String(S.win)) { S.win = 2; win.value = "2"; }
            win.addEventListener("change", function () {
                var nw = Number(win.value) || 2;
                if (S.view) {
                    var c = (S.view.x0 + S.view.x1) / 2;
                    if (trig.shownT !== null) c = trig.shownT + (0.5 - trig.pre) * nw;
                    S.view = { x0: c - nw / 2, x1: c + nw / 2 };
                }
                S.win = nw;
                savePrefs();
                dirty = true; measDirty = true;
            });
        }
        var tm = $("scopeTrigMode");
        if (tm) {
            tm.value = trig.mode;
            tm.addEventListener("change", function () {
                trig.mode = tm.value;
                trig.captures = 0;
                if (trig.mode === "off") {
                    trig.armed = false; trig.pendingT = null;
                    if (!S.held) { S.snap = null; S.view = null; trig.shownT = null; }
                } else {
                    arm();
                }
                dirty = true;
                updateHoldUi();
                updateTrigUi();
            });
        }
        on("scopeTrigCh", "change", function (e) { trig.ch = e.target.value; trig.prev = NaN; savePrefs(); updateTrigUi(); dirty = true; });
        var edge = $("scopeTrigEdge");
        if (edge) { edge.value = trig.edge; edge.addEventListener("change", function () { trig.edge = edge.value; savePrefs(); }); }
        var lvl = $("scopeTrigLevel");
        if (lvl) {
            lvl.value = String(trig.level);
            lvl.addEventListener("change", function () {
                var v = Number(lvl.value);
                if (isFinite(v)) { trig.level = v; trig.prev = NaN; savePrefs(); dirty = true; }
            });
        }
        var pre = $("scopeTrigPre");
        if (pre) { pre.value = String(trig.pre); pre.addEventListener("change", function () { trig.pre = Number(pre.value) || 0.25; savePrefs(); }); }
        on("scopeArmBtn", "click", arm);
        on("scopeCursorBtn", "click", function () {
            S.cursorMode = !S.cursorMode;
            var b = $("scopeCursorBtn");
            if (b) {
                b.classList.toggle("is-held", S.cursorMode);
                b.setAttribute("aria-pressed", S.cursorMode ? "true" : "false");
            }
            if (!S.cursorMode) { S.curA = S.curB = null; S.nextCur = 0; }
            var hint = $("scopeCursorHint");
            if (hint) hint.hidden = !S.cursorMode;
            dirty = true; measDirty = true;
        });
        var xl = $("scopeExcel");
        if (xl) { xl.checked = excelFormat; xl.addEventListener("change", function () { excelFormat = xl.checked; savePrefs(); }); }
        on("scopeExportBtn", "click", function (e) {
            e.stopPropagation();
            var m = $("scopeExportMenu");
            if (m) m.hidden = !m.hidden;
        });
        document.addEventListener("click", function (e) {
            var m = $("scopeExportMenu");
            if (m && !m.hidden && !m.contains(e.target)) m.hidden = true;
        });
        Array.prototype.forEach.call(document.querySelectorAll("[data-scope-export]"), function (b) {
            b.addEventListener("click", function () {
                var kind = b.getAttribute("data-scope-export");
                var m = $("scopeExportMenu");
                if (m) m.hidden = true;
                if (kind === "png") exportPng();
                else if (kind === "server") exportServerCsv();
                else exportCsv(kind);
            });
        });
        updateHoldUi();
        updateTrigUi();
        buildLanes();
        requestAnimationFrame(loop);
    }

    function resize() {
        var w = hostWidth();
        lanes.forEach(function (l, i) {
            l.u.setSize({ width: w, height: LANE_H + (i === lanes.length - 1 ? X_AXIS_H : 0) });
        });
        dirty = true;
    }

    window.HScope = {
        init: init,
        connect: connect,
        ingestTelemetry: ingestTelemetry,
        resize: resize,
        redraw: function () { dirty = true; measDirty = true; },
        clear: clearAll,
        toggleHold: function () {
            if (S.held) {
                setHeld(false);
            } else {
                setHeld(true);
            }
        },
        setHeld: setHeld,
        resetZoom: resetZoom,
        exportCsv: exportCsv,
        exportPng: exportPng,
        _state: S, _trig: trig, _stream: stream, _live: live
    };
})();
