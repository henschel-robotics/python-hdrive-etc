/* CoE object dictionary browser — full-text search, typed SDO read/write.
   Objects with several sub-indices are shown as a collapsible tree row.
   Each writable entry carries a storage badge (EEPROM / EEPROM calc / RAM, from the
   catalog's "storage" field). "Save to EEPROM" = 0x6637 = 1 then 2 (store + reboot). */
(function () {
    var catalog = [];
    var filtered = [];
    var values = new Map();
    var loaded = false;
    var loading = false;
    var group = "all";
    var writableOnly = false;
    var searchTimer = null;
    var MAX_VISIBLE = 400;
    var CHUNK = 64;

    /* Tree state */
    var subCount = new Map();      // index -> number of sub-indices in the catalog
    var expanded = new Set();      // indices opened by the user (no search active)
    var searchClosed = new Set();  // indices closed by the user while a search is active
    var searchActive = false;
    var lastQuery = "";
    var lastGroups = [];           // groups as rendered by the last renderTable()

    /* SDO read queue */
    var queue = [];
    var queueTotal = 0;
    var queueDone = 0;
    var running = false;

    /* EEPROM state */
    var unsaved = new Set();       // EEPROM entries written here since the last save
    var nvmMatch = null;           // 0x66F1:03 (RAM parameter record == EEPROM)
    var nvmBusy = false;

    function el(id) { return document.getElementById(id); }

    function haystack(obj) {
        return [
            obj.indexHex, obj.subHex, String(obj.index), String(obj.sub),
            obj.name || "", obj.objectName || "", obj.type || "",
            obj.access || "", obj.comment || "", obj.group || "", obj.pdo || ""
        ].join(" ").toLowerCase();
    }

    function tokens(q) {
        return String(q || "").toLowerCase().trim().split(/\s+/).filter(Boolean);
    }

    function matches(obj, toks) {
        if (!toks.length) return true;
        var h = obj._hay || (obj._hay = haystack(obj));
        for (var i = 0; i < toks.length; i++) {
            if (h.indexOf(toks[i]) < 0) return false;
        }
        return true;
    }

    function isMulti(index) {
        return (subCount.get(index) || 0) > 1;
    }

    function isOpen(index) {
        return searchActive ? !searchClosed.has(index) : expanded.has(index);
    }

    function setOpenState(index, open) {
        if (searchActive) {
            if (open) searchClosed.delete(index); else searchClosed.add(index);
        } else {
            if (open) expanded.add(index); else expanded.delete(index);
        }
    }

    function statusText() {
        var groups = 0;
        var seen = new Set();
        filtered.forEach(function (o) {
            if (!seen.has(o.index)) { seen.add(o.index); groups++; }
        });
        return groups + " / " + subCount.size + " objects · " + filtered.length +
            (filtered.length === 1 ? " entry" : " entries");
    }

    function setStatus(text) {
        var st = el("coeStatus");
        if (st) st.textContent = text;
    }

    function applyFilter(immediate) {
        var q = el("coeSearch");
        var query = q ? q.value : "";
        var toks = tokens(query);
        searchActive = toks.length > 0;
        if (query !== lastQuery) {
            searchClosed.clear();
            lastQuery = query;
        }
        filtered = catalog.filter(function (obj) {
            if (writableOnly && !obj.writable) return false;
            if (group === "eeprom") {
                if (!isNvm(obj)) return false;
            } else if (group !== "all" && obj.group !== group) return false;
            return matches(obj, toks);
        });
        renderTable();
        if (!running) setStatus(statusText());
        scheduleReadVisible(immediate);
    }

    function rowKey(obj) {
        return obj.index + ":" + obj.sub;
    }

    function accessClass(access) {
        if (access === "ro") return "coe-acc coe-acc--ro";
        if (access === "wo") return "coe-acc coe-acc--wo";
        return "coe-acc coe-acc--rw";
    }

    function isNvm(obj) {
        return obj.storage === "eeprom" || obj.storage === "derived" || obj.storage === "own";
    }

    function nvmBadge(obj) {
        var key = rowKey(obj);
        var kind = obj.storage || "";
        if (!kind) return "";
        var label = { eeprom: "EEPROM", derived: "EEPROM calc", own: "EEPROM", ram: "RAM" }[kind] || kind;
        var cls = "coe-nvm coe-nvm--" + kind;
        var note = obj.storageNote || "";
        if (unsaved.has(key)) {
            label = "unsaved";
            cls = "coe-nvm coe-nvm--unsaved";
            note = "Written to RAM, not in EEPROM yet. " + note;
        }
        return "<span class='" + cls + "' id='coe-nvm-" + key.replace(":", "-") + "' title='" + escapeHtml(note) + "'>" + escapeHtml(label) + "</span>";
    }

    function refreshBadge(obj) {
        var b = el("coe-nvm-" + rowKey(obj).replace(":", "-"));
        if (b) b.outerHTML = nvmBadge(obj);
    }

    function valueCell(obj) {
        var rec = values.get(rowKey(obj));
        if (!rec) return "<span class='coe-val-empty'>—</span>";
        if (rec.error) return "<span class='coe-val-err' title='" + escapeHtml(rec.error) + "'>error</span>";
        var hex = rec.hex ? "<span class='coe-hex'>" + rec.hex + "</span>" : "";
        return "<span class='coe-dec'>" + escapeHtml(String(rec.text)) + "</span>" + hex;
    }

    function escapeHtml(s) {
        return String(s).replace(/[&<>"']/g, function (c) {
            return ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" })[c];
        });
    }

    /* Filtered entries grouped by object index, in catalog order. */
    function buildGroups() {
        var groups = [];
        var byIndex = new Map();
        filtered.forEach(function (o) {
            var g = byIndex.get(o.index);
            if (!g) {
                g = { index: o.index, entries: [], multi: isMulti(o.index) };
                byIndex.set(o.index, g);
                groups.push(g);
            }
            g.entries.push(o);
        });
        return groups;
    }

    function displayName(o, inGroup) {
        if (inGroup && o.sub === 0 && /^subindex 0+$/i.test(o.name || "")) return "Number of entries";
        return o.name;
    }

    function groupRow(g, open) {
        var first = g.entries[0];
        var total = subCount.get(g.index) || g.entries.length;
        var shown = g.entries.length;
        var label = shown === total
            ? total + " sub-indices"
            : shown + " of " + total + " sub-indices";
        var name = first.objectName || first.name;
        return "<tr class='coe-grp' data-grp='" + g.index + "' aria-expanded='" + open + "'>" +
            "<td class='mono coe-idx'>" +
                "<button type='button' class='coe-caret' data-toggle='" + g.index + "' aria-expanded='" + open +
                "' aria-label='Sub-indices of " + first.indexHex + "'></button>" +
                first.indexHex +
            "</td>" +
            "<td class='coe-name' title='" + escapeHtml(name) + "'>" +
                "<div class='coe-name-main'>" + escapeHtml(name) + "</div>" +
                "<div class='coe-name-sub'>" + label + "</div>" +
            "</td>" +
            "<td></td><td></td><td></td><td></td>" +
            "<td class='coe-actions'>" +
                "<button type='button' class='btn btn--outline btn--tiny' data-read-grp='" + g.index + "'>Read all</button>" +
            "</td>" +
        "</tr>";
    }

    function leafRow(o, inGroup, hidden) {
        var key = rowKey(o);
        var rec = values.get(key);
        var draft = rec && rec.text != null && rec.error == null ? rec.text : "";
        var title = escapeHtml((o.objectName && o.objectName !== o.name ? o.objectName + " — " : "") + (o.comment || o.name || ""));
        var idx = inGroup
            ? "<span class='coe-idx-base'>" + o.indexHex + "</span>:" + o.subHex.slice(2)
            : "<span class='coe-caret-space'></span>" + o.indexHex + ":" + o.subHex.slice(2);
        return "<tr data-key='" + key + "'" +
                (inGroup ? " class='coe-sub' data-parent='" + o.index + "'" : "") +
                (hidden ? " hidden" : "") + ">" +
            "<td class='mono coe-idx'>" + idx + "</td>" +
            "<td class='coe-name' title='" + title + "'>" +
                "<div class='coe-name-main'>" + escapeHtml(displayName(o, inGroup)) + "</div>" +
                (o.comment ? "<div class='coe-name-sub'>" + escapeHtml(o.comment) + "</div>" : "") +
            "</td>" +
            "<td class='mono'>" + escapeHtml(o.type) + "</td>" +
            "<td class='coe-acc-cell'><span class='" + accessClass(o.access) + "'>" + escapeHtml(o.access) + "</span>" + nvmBadge(o) + "</td>" +
            "<td class='mono coe-val' id='coe-val-" + key.replace(":", "-") + "'>" + valueCell(o) + "</td>" +
            "<td class='coe-edit'>" +
                (o.writable
                    ? "<input type='text' class='coe-input' data-key='" + key + "' value='" + escapeHtml(String(draft)) + "' spellcheck='false' autocomplete='off' />"
                    : "") +
            "</td>" +
            "<td class='coe-actions'>" +
                "<button type='button' class='btn btn--outline btn--tiny' data-read='" + key + "'>Read</button>" +
                (o.writable
                    ? "<button type='button' class='btn btn--tiny' data-write='" + key + "'>Write</button>"
                    : "") +
            "</td>" +
        "</tr>";
    }

    function renderTable() {
        var body = el("coeBody");
        if (!body) return;
        lastGroups = [];
        if (!filtered.length) {
            body.innerHTML = "<tr><td colspan='7' class='coe-empty'>No objects match this search.</td></tr>";
            return;
        }
        var groups = buildGroups();
        var html = "";
        var rows = 0;
        for (var i = 0; i < groups.length; i++) {
            if (rows >= MAX_VISIBLE) break;
            var g = groups[i];
            lastGroups.push(g);
            if (!g.multi) {
                html += leafRow(g.entries[0], false, false);
                rows++;
                continue;
            }
            var open = isOpen(g.index);
            html += groupRow(g, open);
            rows++;
            for (var j = 0; j < g.entries.length; j++) {
                html += leafRow(g.entries[j], true, !open);
                rows++;
            }
        }
        if (lastGroups.length < groups.length) {
            html += "<tr><td colspan='7' class='coe-empty'>Showing first " + lastGroups.length +
                " of " + groups.length + " objects — refine the search.</td></tr>";
        }
        body.innerHTML = html;
    }

    /* Entries whose rows are shown: single objects plus sub-indices of open groups. */
    function visibleEntries() {
        var out = [];
        lastGroups.forEach(function (g) {
            if (!g.multi || isOpen(g.index)) out.push.apply(out, g.entries);
        });
        return out;
    }

    function groupEntries(index) {
        for (var i = 0; i < lastGroups.length; i++) {
            if (lastGroups[i].index === index) return lastGroups[i].entries;
        }
        return [];
    }

    function applyOpenToDom(index, open) {
        var body = el("coeBody");
        if (!body) return;
        var hdr = body.querySelector("tr.coe-grp[data-grp='" + index + "']");
        if (hdr) {
            hdr.setAttribute("aria-expanded", String(open));
            var caret = hdr.querySelector(".coe-caret");
            if (caret) caret.setAttribute("aria-expanded", String(open));
        }
        body.querySelectorAll("tr[data-parent='" + index + "']").forEach(function (r) {
            r.hidden = !open;
        });
    }

    function toggleGroup(index) {
        var open = !isOpen(index);
        setOpenState(index, open);
        applyOpenToDom(index, open);
        if (open) enqueue(groupEntries(index), false);
    }

    function setAllGroups(open) {
        var toRead = [];
        lastGroups.forEach(function (g) {
            if (!g.multi || isOpen(g.index) === open) return;
            setOpenState(g.index, open);
            applyOpenToDom(g.index, open);
            if (open) {
                g.entries.forEach(function (o) {
                    if (!values.has(rowKey(o))) toRead.push(o);
                });
            }
        });
        if (toRead.length) enqueue(toRead, false);
    }

    function parseKey(key) {
        var p = String(key).split(":");
        return { index: parseInt(p[0], 10), sub: parseInt(p[1], 10) };
    }

    function applyResult(res) {
        if (!res || res.index == null) return;
        var key = res.index + ":" + res.sub;
        if (res.ok === false || res.error) {
            values.set(key, { error: res.error || "read failed" });
        } else {
            values.set(key, { text: res.text, hex: res.hex, value: res.value });
        }
        var cell = el("coe-val-" + res.index + "-" + res.sub);
        var obj = catalog.find(function (o) { return o.index === res.index && o.sub === res.sub; });
        if (cell && obj) cell.innerHTML = valueCell(obj);
        var input = document.querySelector(".coe-input[data-key='" + key + "']");
        var rec = values.get(key);
        if (input && rec && rec.text != null && !rec.error) input.value = rec.text;
    }

    async function readOne(key) {
        var ids = parseKey(key);
        var r = await fetch(host + "api/sdo?index=" + ids.index + "&sub=" + ids.sub);
        var data = await r.json();
        if (data.error && data.ok !== true) {
            applyResult({ ok: false, index: ids.index, sub: ids.sub, error: data.error });
            if (typeof guiToast === "function") guiToast(data.error, "error");
            return;
        }
        applyResult(data);
    }

    async function writeOne(key) {
        var ids = parseKey(key);
        var input = document.querySelector(".coe-input[data-key='" + key + "']");
        var value = input ? input.value : "";
        if (value === "") {
            if (typeof guiToast === "function") guiToast("Enter a value to write.", "warning");
            return;
        }
        var r = await fetch(host + "api/sdo", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ index: ids.index, sub: ids.sub, value: value })
        });
        var data = await r.json();
        if (data.error && data.ok !== true) {
            applyResult({ ok: false, index: ids.index, sub: ids.sub, error: data.error });
            if (typeof guiToast === "function") guiToast("Write failed: " + data.error, "error");
            return;
        }
        applyResult(data);
        var obj = catalog.find(function (o) { return o.index === ids.index && o.sub === ids.sub; });
        var note = "";
        if (obj && (obj.storage === "eeprom" || obj.storage === "derived")) {
            unsaved.add(key);
            refreshBadge(obj);
            renderNvmState();
            note = " · in RAM, not saved to EEPROM yet";
        } else if (obj && obj.storage === "ram") {
            note = " · RAM only";
        }
        if (typeof guiToast === "function") {
            guiToast("Wrote " + data.text + (data.hex ? " (" + data.hex + ")" : "") + note, "success");
        }
    }

    /* ---- EEPROM status (0x66F1) and save ---- */

    function renderNvmState(liveHex, nvmHex) {
        var st = el("coeNvmState");
        var det = el("coeNvmDetail");
        if (!st) return;
        var dirty = nvmMatch === false || unsaved.size > 0;
        if (nvmMatch === null && !unsaved.size) {
            st.textContent = "EEPROM: —";
            st.className = "coe-nvm-state";
        } else if (dirty) {
            st.textContent = "EEPROM: unsaved changes";
            st.className = "coe-nvm-state coe-nvm-state--dirty";
        } else {
            st.textContent = "EEPROM: saved";
            st.className = "coe-nvm-state coe-nvm-state--ok";
        }
        if (det) {
            var parts = [];
            if (liveHex !== undefined) {
                det._crc = "RAM " + (liveHex || "—") + " · EEPROM " + (nvmHex || "—");
            }
            if (det._crc) parts.push(det._crc);
            if (unsaved.size) parts.push(unsaved.size + (unsaved.size === 1 ? " value" : " values") + " written here");
            det.textContent = parts.join(" · ");
        }
    }

    async function refreshNvm() {
        var btn = el("coeNvmSave");
        if (window._driveGeneration === "infineon") {   // no 0x66F1 there: only what was written here is known
            nvmMatch = null;
            renderNvmState();
            if (btn && !nvmBusy) btn.disabled = false;
            return;
        }
        try {
            var r = await fetch(host + "api/param-integrity");
            var data = await r.json();
            if (data.error && !data.ok) throw new Error(data.error);
            nvmMatch = data.match === true ? true : (data.match === false ? false : null);
            renderNvmState(data.live_crc_hex, data.nvm_crc_hex);
            if (btn && !nvmBusy) {
                btn.disabled = false;
                btn.title = "Take the RAM parameters into the record (0x6637 = 1), save them to EEPROM and reboot (0x6637 = 2)";
            }
        } catch (e) {
            nvmMatch = null;
            renderNvmState("", "");
            if (btn && !nvmBusy) {
                btn.disabled = true;
                btn.title = "Connect the drive first";
            }
        }
    }

    async function saveNvm() {
        if (nvmBusy) return;
        var list = Array.from(unsaved).map(function (k) {
            var o = catalog.find(function (c) { return rowKey(c) === k; });
            return o ? o.indexHex + (isMulti(o.index) ? ":" + o.subHex.slice(2) : "") : k;
        });
        var ok = await guiConfirmPanel(el("coeNvmConfirm"), {
            title: "Save to EEPROM?",
            message: "Takes all parameters from RAM into the parameter record (0x6637 = 1), writes it to EEPROM and reboots the drive (0x6637 = 2). " +
                (list.length ? "Written here: " + list.join(", ") + ". " : "") +
                "The motor is switched off for the write. Reconnect after the drive boots.",
            confirmLabel: "Save & reboot",
            cancelLabel: "Cancel"
        });
        if (!ok) return;
        var btn = el("coeNvmSave");
        nvmBusy = true;
        if (btn) btn.disabled = true;
        var st = el("coeNvmState");
        if (st) { st.textContent = "EEPROM: saving…"; st.className = "coe-nvm-state"; }
        try {
            if (typeof _telemetryAbort !== "undefined" && _telemetryAbort) {
                try { _telemetryAbort.abort(); } catch (e) { /* ignore */ }
            }
            var r = await fetch(host + "api/coe-store", { method: "POST" });
            var data = await r.json();
            if (data.error) throw new Error(data.error);
            var saved = Array.from(unsaved);
            unsaved.clear();
            saved.forEach(function (k) {
                var o = catalog.find(function (c) { return rowKey(c) === k; });
                if (o) refreshBadge(o);
            });
            values.clear();
            nvmMatch = null;
            if (st) { st.textContent = "EEPROM: saved, drive rebooting"; st.className = "coe-nvm-state coe-nvm-state--ok"; }
            var det = el("coeNvmDetail");
            if (det) { det._crc = ""; det.textContent = "Reconnect, then the CRC check runs again"; }
            if (typeof netUpdateStatus === "function") netUpdateStatus(false);
            if (typeof guiToast === "function") guiToast(data.note || "Saved. Reconnect after reboot.", "info");
        } catch (e) {
            if (typeof guiToast === "function") guiToast("Save failed: " + (e.message || e), "error");
            await refreshNvm();
        } finally {
            nvmBusy = false;
            if (btn) btn.disabled = false;
        }
    }

    function scheduleReadVisible(immediate) {
        if (searchTimer) {
            clearTimeout(searchTimer);
            searchTimer = null;
        }
        if (immediate) {
            readVisible();
            return;
        }
        searchTimer = setTimeout(function () {
            searchTimer = null;
            readVisible();
        }, 250);
    }

    function readVisible() {
        enqueue(visibleEntries(), true);
    }

    /* replace = true drops pending reads (new filter); false appends (expand / read all). */
    function enqueue(list, replace) {
        if (replace) {
            queue = [];
            queueTotal = 0;
            queueDone = 0;
        }
        var pending = new Set(queue.map(rowKey));
        list.forEach(function (o) {
            var k = rowKey(o);
            if (pending.has(k)) return;
            pending.add(k);
            queue.push(o);
            queueTotal++;
        });
        if (!running && queue.length) runQueue();
    }

    async function runQueue() {
        running = true;
        try {
            while (queue.length) {
                var slice = queue.splice(0, CHUNK);
                setStatus("Reading " + Math.min(queueDone + slice.length, queueTotal) + " / " + queueTotal + "…");
                var r = await fetch(host + "api/sdo-read", {
                    method: "POST",
                    headers: { "Content-Type": "application/json" },
                    body: JSON.stringify({
                        entries: slice.map(function (o) { return { index: o.index, sub: o.sub }; })
                    })
                });
                var data = await r.json();
                if (data.error) {
                    if (typeof guiToast === "function") guiToast(data.error, "error");
                    queue = [];
                    break;
                }
                (data.results || []).forEach(applyResult);
                queueDone += slice.length;
            }
        } catch (e) {
            queue = [];
            if (typeof guiToast === "function") guiToast(String(e.message || e), "error");
        } finally {
            running = false;
            queueTotal = 0;
            queueDone = 0;
            setStatus(statusText());
        }
    }

    async function loadCatalog() {
        if (loaded || loading) return;
        loading = true;
        try {
            var r = await fetch(host + "api/coe-dictionary");
            var data = await r.json();
            if (data.error) throw new Error(data.error);
            catalog = data.objects || [];
            subCount = new Map();
            catalog.forEach(function (o) {
                subCount.set(o.index, (subCount.get(o.index) || 0) + 1);
            });
            loaded = true;
            applyFilter(true);
        } catch (e) {
            var body = el("coeBody");
            if (body) {
                body.innerHTML = "<tr><td colspan='7' class='coe-empty'>Failed to load dictionary: "
                    + escapeHtml(e.message || String(e)) + "</td></tr>";
            }
        } finally {
            loading = false;
        }
    }

    function onClick(ev) {
        var t = ev.target;
        if (!t || !t.closest) return;
        var b;
        if ((b = t.closest("[data-read]"))) {
            readOne(b.getAttribute("data-read"));
            return;
        }
        if ((b = t.closest("[data-write]"))) {
            writeOne(b.getAttribute("data-write"));
            return;
        }
        if ((b = t.closest("[data-read-grp]"))) {
            enqueue(groupEntries(parseInt(b.getAttribute("data-read-grp"), 10)), false);
            return;
        }
        if ((b = t.closest("[data-toggle]"))) {
            toggleGroup(parseInt(b.getAttribute("data-toggle"), 10));
            return;
        }
        var hdr = t.closest("tr.coe-grp");
        if (hdr && !t.closest("button, input, a")) {
            toggleGroup(parseInt(hdr.getAttribute("data-grp"), 10));
            return;
        }
        if ((b = t.closest("[data-group]"))) {
            group = b.getAttribute("data-group");
            document.querySelectorAll(".coe-chip[data-group]").forEach(function (c) {
                c.classList.toggle("is-on", c.getAttribute("data-group") === group);
            });
            applyFilter(true);
        }
    }

    function bind() {
        var page = el("coeDictCont");
        if (!page || page._coeBound) return;
        page._coeBound = true;
        page.addEventListener("click", onClick);
        var search = el("coeSearch");
        if (search) {
            search.addEventListener("input", function () { applyFilter(false); });
            search.addEventListener("keydown", function (e) {
                if (e.key === "Enter") readVisible();
            });
        }
        var wr = el("coeWritableOnly");
        if (wr) wr.addEventListener("change", function () {
            writableOnly = !!wr.checked;
            applyFilter(true);
        });
        var rv = el("coeReadVisible");
        if (rv) rv.addEventListener("click", readVisible);
        var ea = el("coeExpandAll");
        if (ea) ea.addEventListener("click", function () { setAllGroups(true); });
        var ca = el("coeCollapseAll");
        if (ca) ca.addEventListener("click", function () { setAllGroups(false); });
        var sv = el("coeNvmSave");
        if (sv) sv.addEventListener("click", saveNvm);
        page.addEventListener("keydown", function (e) {
            if (e.key !== "Enter") return;
            var inp = e.target && e.target.classList && e.target.classList.contains("coe-input");
            if (!inp) return;
            e.preventDefault();
            writeOne(e.target.getAttribute("data-key"));
        });
    }

    /** Another drive generation has another object list. */
    window.coeDictReload = function () {
        loaded = false;
        catalog = [];
        queue = [];
        unsaved.clear();
        nvmMatch = null;
        var page = el("coeDictCont");
        if (page && page.style.display !== "none") window.coeDictShow();
    };

    window.coeDictShow = function () {
        bind();
        if (loaded) applyFilter(true);
        else loadCatalog();
        refreshNvm();
        var search = el("coeSearch");
        if (search) setTimeout(function () { search.focus(); }, 50);
    };
})();
