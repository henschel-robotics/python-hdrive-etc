// HTML field generator functions
function generateSlider(field, index, subindex, title, unit, text, min, max, divID = "", step = "1", initial) {
    let name = "m" + index + "s" + subindex;
    var element = byId(field);
    const start = (initial !== undefined && initial !== null && initial !== "") ? String(initial) : "0";

    element.insertAdjacentHTML("beforeend",
        "<div class='slidecontainer' id='" + divID + "'>" +
        "<div class='slider-head'><h2>" + title + "</h2>" +
        "<div class='textBox'>" +
        "<input class='input_text' type='number' id='" + name + "_I' for='" + name + "' value='" + start + "' step='" + step + "' " +
        "onkeydown='if(event.key===\"Enter\"){submitSliderText(this);this.blur();}' " +
        "onchange='submitSliderText(this);' />" +
        "<h4>" + unit + "</h4></div></div>" +
        "<input class='slider' type='range' id='" + name + "' for='" + name + "_I' min='" + min + "' max='" + max + "' step='" + step + "' value='" + start + "' " +
        "oninput='" + name + "_I.value = this.value; paintSlider(this); sliderInput(this);' />" +
        "</div>");
    const sl = element.lastElementChild && element.lastElementChild.querySelector("input.slider");
    if (sl && typeof paintSlider === "function") paintSlider(sl);
    fieldstoUpdate.push([index, subindex]);
}

function addSaveToEEprom(field) {
    var element = byId(field);
    element.innerHTML +=
        "<div class='box'><h2>Save values and reset drive</h2>" +
        "<div class='box_content'>" +
        "<a href='#'' class='btn' onClick='saveToEEPROM();'>Save values to EEPROM</a>" +
        "<div class='saveEEPROM'></div></div></div>"
}

function generateBoxTitle(field, title, info, tag) {
    var element = byId(field);
    element.innerHTML +=
        "<div class='box wide'><"+tag+">" + title + "</"+tag+">"+
        "<h3>" + info + "</h3></div>";
}

function generateBoxContent(field, index, subindex, title, min, max, unit, desc, divToHide = "", inputType = "number", value = "") {
    let id = "m" + index + "s" + subindex;
    var element = byId(field);
    const wrapId = divToHide ? " id='" + divToHide + "'" : "";
    element.insertAdjacentHTML("beforeend",
        "<div class='box'" + wrapId + "><h2>" + title + "</h2>" +
        "<div class='box_content'><div class='textBox'>" +
        "<input name='" + title + "' type='" + inputType + "' id='" + id + "' data-od='" + index + "," + subindex + "' max='" + max + "' min='" + min + "'" +
        (value !== "" ? " value='" + value + "'" : "") +
        " onInput='checkInputField(this);' " +
        "onkeydown='if(event.key===\"Enter\"){event.preventDefault();if(typeof commitOdField===\"function\")commitOdField(this);}' />" +
        "<h4>" + unit + "</h4>" +
        "<span class='od-field-badge' id='" + id + "_badge' hidden></span>" +
        "</div><p>" + desc + "</p></div></div>");
    if (index !== "driveName")
        fieldstoUpdate.push([index, subindex]);
}

function generateSwitch(field, index, subindex, title, txt, divToToggle = "", data = "") {
    let name = "m" + index + "s" + subindex;
    var element = byId(field);
    element.innerHTML += "<div class='box'>" +
        "<h2>" + title + "</h2>" +
        "<div class='box_content'>" +
        "<div class='flipswitch'>" +
        "<input type='checkbox' name='flipswitch' class='flipswitch-cb' id='" + name + "' data-cia-mode='" + data + "' onchange='checkboxChangeHandler(this, \"" + divToToggle + "\", " + data + ");' >" +
        "<label class='flipswitch-label' for='" + name + "'>" +
        "<div class='flipswitch-inner'></div>" +
        "<div class='flipswitch-switch'></div>" +
        "</label></div><p>" + txt + "</p></div></div>";

    fieldstoUpdateSwitch.push([index, subindex, divToToggle, data]);
}

function generateLiveContent(field, index, subindex, title, unit) {
    var element = byId(field);
    element.innerHTML +=
        "<div class='live-row'>" +
        "<h2>" + title + "</h2>" +
        "<h3><div id='live_m" + index + "s" + subindex + "'>0</div></h3>" +
        "<h4>" + unit + "</h4>" +
        "</div>";
}

function generateLiveContentTitle(field, title) {
    var element = byId(field);
    element.innerHTML += "<h1>" + title + "</h1>";
}
