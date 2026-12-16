const fingerNames = {thumb: "拇指", index: "食指", mid: "中指", ring: "无名指", pinky: "小指"};
const jointNames = {
  MCP_joint: "MCP", PIP_joint: "PIP", DIP_joint: "DIP", swing_joint: "侧摆",
  rota_block_joint: "基座轴 1", rotaback_joint2: "基座轴 2",
};

export class CommandCompensation {
  constructor(panel, {defaults, max_gain}, apply) {
    this.defaults = defaults;
    this.apply = apply;
    this.live = null;
    this.locked = false;
    this.panel = panel;
    this.master = panel.querySelector("#gain-enabled");
    this.editor = panel.querySelector("#gain-editor");
    this.edit = panel.querySelector("#gain-edit");
    this.reset = panel.querySelector("#gain-reset");
    this.status = panel.querySelector("#gain-status");
    this.sync = panel.querySelector("#gain-sync");
    this.retry = panel.querySelector("#gain-retry");
    this.retry.onclick = () => this.flush();
    this.fingers = {};
    this.inputs = {};
    const groups = panel.querySelector("#gain-groups");
    for (const [finger, name] of Object.entries(fingerNames)) {
      const group = document.createElement("fieldset");
      const legend = document.createElement("legend");
      const toggle = document.createElement("label");
      const checkbox = document.createElement("input");
      checkbox.type = "checkbox";
      checkbox.id = "gain-" + finger;
      this.fingers[finger] = checkbox;
      toggle.append(checkbox, name);
      legend.append(toggle);
      group.append(legend);
      for (const [suffix, label] of Object.entries(jointNames)) {
        const key = finger + "_" + suffix;
        if (!(key in defaults.gains)) continue;
        const field = document.createElement("label");
        const input = document.createElement("input");
        Object.assign(input, {type: "number", id: "gain-" + key, min: 0, max: max_gain,
          step: "0.01", required: true});
        input.setAttribute("aria-label", name + " " + label);
        field.append(label, input);
        group.append(field);
        this.inputs[key] = input;
      }
      groups.append(group);
    }
    this.edit.onclick = () => this.expand(this.editor.hidden);
    this.reset.onclick = () => {
      this.fill(this.defaults);
      this.save();
    };
    panel.addEventListener("input", event => {
      // An unfinished number must not block switching a different finger off.
      if (event.target.type === "checkbox") {
        for (const field of panel.querySelectorAll("input:invalid")) field.value = field.defaultValue;
      }
      this.refresh();
      this.save(event.target.type === "number" ? 160 : 0);
    });
    panel.addEventListener("change", event => {
      if (event.target.type === "number" && this.live?.timer) this.flush();
    });
    panel.hidden = false;
  }

  expand(open) {
    this.editor.hidden = !open;
    this.edit.setAttribute("aria-expanded", String(open));
    this.edit.textContent = open ? "收起系数" : "调整系数";
  }

  load(model, side) {
    const suffix = model + ":" + side;
    this.key = "command-compensation-v2:" + suffix;
    let saved;
    try {
      saved = JSON.parse(localStorage.getItem(this.key));
      if (!saved) {
        // Keep calibrated gains, but do not inherit the former opt-out switch.
        const old = JSON.parse(localStorage.getItem("command-compensation-v1:" + suffix));
        if (old) saved = {...old, enabled: false};
      }
    } catch { /* Storage may be unavailable. */ }
    this.fill(saved || this.defaults);
  }

  fill(settings) {
    this.master.checked = typeof settings.enabled === "boolean" ? settings.enabled : this.defaults.enabled;
    for (const [finger, checkbox] of Object.entries(this.fingers)) {
      const enabled = settings.fingers?.[finger];
      checkbox.checked = typeof enabled === "boolean" ? enabled : this.defaults.fingers[finger];
    }
    for (const [key, input] of Object.entries(this.inputs)) {
      const value = settings.gains?.[key];
      input.disabled = false;
      input.value = Number.isFinite(value) ? value : this.defaults.gains[key];
      if (!input.validity.valid) input.value = this.defaults.gains[key];
      input.defaultValue = input.value;
    }
    this.refresh();
  }

  refresh(locked = this.locked, session = this.live?.session) {
    if (session !== this.live?.session) {
      clearTimeout(this.live?.timer);
      this.live = session ? {session, revision: 0} : null;
    }
    this.locked = locked;
    this.master.disabled = this.reset.disabled = locked;
    for (const checkbox of Object.values(this.fingers)) checkbox.disabled = locked || !this.master.checked;
    for (const [key, input] of Object.entries(this.inputs)) {
      const finger = this.fingers[key.split("_")[0]];
      const disabled = finger.disabled || !finger.checked;
      if (!input.disabled && input.validity.valid) input.defaultValue = input.value;
      if (disabled && !input.validity.valid) input.value = input.defaultValue;
      input.disabled = disabled;
    }
    const count = Object.values(this.fingers).filter(box => box.checked).length;
    this.status.textContent = this.master.checked ? count + " / 5 指开启" : "全部使用原槽位值";
    this.renderSync();
  }

  renderSync() {
    const live = this.live;
    const invalid = this.panel.querySelector("input:invalid");
    this.retry.hidden = !live?.failed || !!invalid;
    this.sync.toggleAttribute("data-error", !!invalid || !!live?.failed);
    if (invalid) this.sync.textContent = "请输入 0–2 之间的倍率，最多两位小数";
    else if (!live) this.sync.textContent = "";
    else if (live.failed) this.sync.textContent = "系数同步失败";
    else if (live.pending) this.sync.textContent = "正在同步系数…";
    else this.sync.textContent = live.revision ? "系数已同步" : "实时调整已开启";
  }

  validate() {
    const invalid = this.panel.querySelector("input:invalid");
    if (!invalid) return true;
    this.expand(true);
    invalid.reportValidity();
    return false;
  }

  settings() {
    const fingers = {}, gains = {};
    for (const [finger, checkbox] of Object.entries(this.fingers)) fingers[finger] = checkbox.checked;
    for (const [key, input] of Object.entries(this.inputs)) gains[key] = input.valueAsNumber;
    return {enabled: this.master.checked, fingers, gains};
  }

  save(delay = 0) {
    const live = this.live;
    if (this.panel.querySelector("input:invalid")) {
      // Discard a partial number, e.g. the first digit before the decimal point.
      if (live?.timer) {
        clearTimeout(live.timer);
        live.timer = null;
        live.pending = null;
      }
      return;
    }
    const settings = this.settings();
    try { localStorage.setItem(this.key, JSON.stringify(settings)); }
    catch { this.status.textContent = "浏览器存储不可用，设置仅本页有效"; }
    if (!live) return;
    clearTimeout(live.timer);
    live.failed = false;
    live.pending = {session: live.session, revision: ++live.revision, command_compensation: settings};
    this.renderSync();
    if (delay) live.timer = setTimeout(() => this.flush(), delay);
    else this.flush();
  }

  async flush() {
    const live = this.live;
    if (!live?.pending) return;
    clearTimeout(live.timer);
    live.timer = null;
    if (live.sending) return;
    live.sending = true;
    live.failed = false;
    this.renderSync();
    const change = live.pending;
    try {
      await this.apply(change);
      if (live.pending === change) live.pending = null;
    } catch {
      live.failed = live.pending === change;
    } finally {
      live.sending = false;
      if (live === this.live) {
        this.renderSync();
        if (live.pending && !live.failed && !live.timer) this.flush();
      }
    }
  }
}
