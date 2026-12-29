// gets the element by id
var ROM_byId = function (id) { return document.getElementById(id); };

// gets the element by id
var byId = function (id) { return document.getElementById(id); };

// Set value of a element
function ROM_setV(name, v) {
    if (v != null && name != null) {
        if (byId(name) != null)
            byId(name).value = v;
    }
}

async function ROM_readName() {
    const url = `${host}getData.cgi?nam`;

    try {
        const response = await fetch(url);

        if (!response.ok) {
            throw new Error(`Failed to fetch data (${response.status})`);
            throw new Error(`Failed to fetch data (${response.status})`);
        }

        const text = await response.text();
        return text;
    } catch (error) {
        console.error(error);
        return null;
    }
}

async function ROM_readOBJ(index, subindex) {
    if (!index && index !== 0) {
        console.error("ROM_readOBJ::index is empty");
        return;
    }

    const url = `${host}getData.cgi?obj=${index}&sub=${subindex}`;

    try {
        const response = await fetch(url);

        if (!response.ok) {
            throw new Error(`Failed to fetch data (${response.status})`);
        }

        const text = await response.text();
        return text;
    } catch (error) {
        console.error(error);
        return null;
    }
}

async function ROM_sendXHRRequest(post, host, blob = null, requestHeader = null) {
    const xhr = new XMLHttpRequest();
    xhr.open(post, host, true);
    if (requestHeader != null)
        xhr.setRequestHeader("Content-Type", requestHeader);

    return new Promise((resolve, reject) => {
        xhr.onloadend = () => {
            if (xhr.status >= 200 && xhr.status < 300) {
                resolve(xhr.response);
            } else {
                reject(new Error(`XHR request failed with status ${xhr.status}`));
            }
        };

        xhr.onerror = () => {
            reject(new Error("XHR request encountered an error"));
        };

        xhr.send(blob);
    });
}

async function ROM_writeOBJ(index, subindex, value, opts) {
    const relative = opts && opts.relative;
    const relAttr = relative ? ' rel="1"' : "";
    const string = `<objWrite a="${index}" b="${subindex}" c="${value}"${relAttr} />`;
    const blob = new Blob([string], { type: "text/plain" });

    try {
        await ROM_sendXHRRequest("POST", `${host}writeTicket`, blob);
    } catch (error) {
        console.error(error);
    }
}

async function ROM_writeOBJList(objectList) {
    for (let ii = 0; ii < objectList.length; ++ii) {
        let [index, subindex, value] = objectList[ii];

        const string = `<objWrite a="${index}" b="${subindex}" c="${value}" />`;
        const blob = new Blob([string], { type: "text/plain" });

        try {
            await ROM_sendXHRRequest("POST", `${host}writeTicket`, blob);
        } catch (error) {
            console.error(error);
        }
    }
}

// Look up a value from the objectsFromDrive map (keys are hex strings like "6064,0")
function getObjValue(index, subindex) {
    const idx = String(index).toLowerCase();
    const sub = String(subindex).toLowerCase();
    const keys = [idx + "," + sub];
    const asDec = parseInt(idx, 16);
    if (!isNaN(asDec)) {
        keys.push(asDec.toString(16) + "," + parseInt(sub, 16).toString(16));
        keys.push(String(asDec) + "," + String(parseInt(sub, 16)));
    }
    for (const key of keys) {
        if (objectsFromDrive.has(key))
            return objectsFromDrive.get(key);
    }
    return undefined;
}

/** CoE 0x1018:02 — 0 = NEMA17, 1 = NEMA23 (also accepts "0x00000001"). */
function parseDriveProductCode(raw) {
    if (raw === undefined || raw === null || raw === "") return NaN;
    if (typeof raw === "number") {
        if (!Number.isFinite(raw)) return NaN;
        const n = raw | 0;
        return (n === 0 || n === 1) ? n : NaN;
    }
    const s = String(raw).trim();
    const n = parseInt(s, /x/i.test(s) ? 16 : 10);
    return (n === 0 || n === 1) ? n : NaN;
}

function driveProductCode() {
    const sel = byId("m1018s2");
    if (sel && sel.tagName === "SELECT" && sel.dataset.user === "1") {
        const fromSel = parseDriveProductCode(sel.value);
        if (fromSel === 0 || fromSel === 1) return fromSel;
    }
    const fromOd = parseDriveProductCode(getObjValue("1018", "2"));
    if (fromOd === 0 || fromOd === 1) return fromOd;
    return parseDriveProductCode(window._driveProductCode);
}

function nemaLabelFromProductCode(raw) {
    const pc = parseDriveProductCode(raw);
    if (pc === 1) return "NEMA23";
    if (pc === 0) return "NEMA17";
    return "";
}

/** Infineon and STM32 drives share the product codes; only the STM32 name ends with 2. */
function driveDeviceNameFromProductCode(raw, generation) {
    const suffix = (generation || window._driveGeneration) === "infineon" ? "-ETC" : "-ETC2";
    const pc = parseDriveProductCode(raw);
    if (pc === 1) return "HDrive23" + suffix;
    if (pc === 0) return "HDrive17" + suffix;
    return "";
}

function driveNemaLabel() {
    return nemaLabelFromProductCode(driveProductCode());
}

function driveDeviceName() {
    return driveDeviceNameFromProductCode(driveProductCode());
}

function applyDriveIdentityUi() {
    const pc = driveProductCode();
    if (pc === 0 || pc === 1) window._driveProductCode = pc;
    const device = driveDeviceName();
    const shown = device || "—";

    const driveEl = byId("app-drive");
    if (driveEl) {
        driveEl.textContent = shown;
        driveEl.title = device ? ("0x1018:02 = " + pc) : "";
    }
    const homeNema = byId("home-nema");
    if (homeNema) homeNema.textContent = shown;
    const sideDev = byId("m1008s0");
    if (sideDev && device) sideDev.textContent = device;
    const motorField = byId("m1018s2");
    if (motorField && motorField !== document.activeElement && motorField.dataset.user !== "1") {
        if (motorField.tagName === "SELECT") {
            if (pc === 0 || pc === 1) motorField.value = String(pc);
        } else if (motorField.tagName === "INPUT" || motorField.tagName === "TEXTAREA") {
            motorField.value = shown;
        } else {
            motorField.textContent = shown;
        }
    }
}

/** Torque slider range from CoE: 0x1018:02 (0=HDrive17 → 600 mNm, 1=HDrive23 → 2000 mNm).
 *  Target torque 0x6071 is also clamped to Max torque 0x6072. */
function driveTorqueTypeCap() {
    const pc = driveProductCode();
    if (pc === 1) return 2000;
    if (pc === 0) return 600;
    if (typeof window._driveMaxTorqueMnm === "number" && window._driveMaxTorqueMnm >= 10)
        return window._driveMaxTorqueMnm >= 1000 ? 2000 : 600;
    return 600;
}

function paintSlider(el) {
    if (!el || el.type !== "range") return;
    const min = parseFloat(el.min);
    const max = parseFloat(el.max);
    const val = parseFloat(el.value);
    if (!isFinite(min) || !isFinite(max) || max === min) {
        el.style.setProperty("--fill-start", "0%");
        el.style.setProperty("--fill-end", "0%");
        return;
    }
    const pct = ((val - min) / (max - min)) * 100;
    if (min < 0 && max > 0) {
        const zero = (0 - min) / (max - min) * 100;
        el.style.setProperty("--fill-start", Math.min(zero, pct) + "%");
        el.style.setProperty("--fill-end", Math.max(zero, pct) + "%");
    } else {
        el.style.setProperty("--fill-start", "0%");
        el.style.setProperty("--fill-end", pct + "%");
    }
}

function paintAllSliders(root) {
    const scope = root && root.querySelectorAll ? root : document;
    scope.querySelectorAll("input.slider[type='range']").forEach(paintSlider);
}

function applyTorqueSliderLimits() {
    const typeCap = driveTorqueTypeCap();
    const t6072raw = getObjValue("6072", "0");
    const t6072 = t6072raw !== undefined && t6072raw !== null && !isNaN(Number(t6072raw))
        ? Number(t6072raw) : NaN;
    const cmdCap = (t6072 > 0 && isFinite(t6072))
        ? Math.max(10, Math.min(typeCap, t6072))
        : typeCap;
    window._driveMaxTorqueMnm = cmdCap;
    applyDriveIdentityUi();

    function syncPair(sliderId, inputId, min, max, indexHex, subHex, writeIfClamped) {
        const ranges = document.querySelectorAll(
            "input.slider[type='range']#" + sliderId
        );
        ranges.forEach(function (sl) {
            sl.min = min;
            sl.max = max;
            let v = parseFloat(sl.value);
            if (isNaN(v)) return;
            let clamped = v;
            if (v > max) clamped = max;
            else if (v < min) clamped = min;
            if (clamped !== v) {
                sl.value = clamped;
                const ti = document.getElementById(inputId);
                if (ti) ti.value = clamped;
                if (writeIfClamped)
                    ROM_writeOBJ(indexHex, subHex, Math.round(clamped));
            }
            paintSlider(sl);
        });
        if (inputId) {
            document.querySelectorAll("#" + inputId).forEach(function (ti) {
                if (ti.type === "number") {
                    ti.min = min;
                    ti.max = max;
                }
            });
        }
    }

    syncPair("m6072s0", "m6072s0_I", 10, typeCap, "6072", "0", false);
    const stepperCb = document.querySelector("#speedCont_ input.flipswitch-cb[data-cia-mode='134']");
    const stepperOn = !!(stepperCb && stepperCb.checked);
    // Attribute selector: duplicate ids exist in the live sidebar.
    function syncTorqueCmd(min, max, writeIfClamped) {
        const ranges = document.querySelectorAll('input.slider[id="m6071s0"]');
        ranges.forEach(function (sl) {
            sl.min = min;
            sl.max = max;
            let v = parseFloat(sl.value);
            if (isNaN(v)) return;
            let clamped = v;
            if (v > max) clamped = max;
            else if (v < min) clamped = min;
            if (clamped !== v) {
                sl.value = clamped;
                const ti = document.querySelector('input[id="m6071s0_I"]');
                if (ti) ti.value = clamped;
                if (writeIfClamped)
                    ROM_writeOBJ("6071", "0", Math.round(clamped));
            }
            paintSlider(sl);
        });
        document.querySelectorAll('input[id="m6071s0_I"]').forEach(function (ti) {
            if (ti.type === "number") {
                ti.min = min;
                ti.max = max;
            }
        });
    }
    // Stepper uses 0x6071 as open-loop current; do not clip it to FOC Max torque 0x6072.
    if (stepperOn)
        syncTorqueCmd(0, typeCap, false);
    else
        syncTorqueCmd(-cmdCap, cmdCap, true);

    var lutSl = document.getElementById("rippleLutTorque");
    if (lutSl) {
        lutSl.min = -cmdCap;
        lutSl.max = cmdCap;
        var lv = parseFloat(lutSl.value);
        if (isFinite(lv)) {
            if (lv > cmdCap) lv = cmdCap;
            else if (lv < -cmdCap) lv = -cmdCap;
            lutSl.value = lv;
            var lti = document.getElementById("rippleLutTorque_I");
            if (lti) {
                lti.min = -cmdCap;
                lti.max = cmdCap;
                lti.value = lv;
            }
            paintSlider(lutSl);
        }
    }
}

async function ROM_readOBJList(callBack) {
    const url = `${host}getData.cgi?objL`;
    let text = null;
    try {
        const response = await fetch(url);
        if (!response.ok) throw new Error(`Failed to fetch data (${response.status})`);

        text = await response.text();
        // Format from server: "decimal_index,decimal_subindex,value;..."
        // Convert to hex string keys for lookup
        const entries = text.split(";");
        entries.forEach(entry => {
            const parts = entry.split(",");
            if (parts.length >= 3) {
                let idx = parseInt(parts[0]).toString(16);  // decimal → hex string
                let sub = parseInt(parts[1]).toString(16);
                let raw = parts.slice(2).join(",");
                let num = parseFloat(raw);
                let val = (isNaN(num) || String(num) !== raw.trim()) ? raw : num;
                objectsFromDrive.set(idx + "," + sub, val);
            }
        });
    } catch (error) {
        console.error(error);
    } finally {
        if (typeof callBack === "function") {
            try {
                callBack();
            } catch (e) {
                console.error("ROM_readOBJList callback", e);
            }
        }
    }
    return text;
}