"""网页手势的 SDK 槽位倍率。实物跟踪启用 Mink 时，先将补偿后的槽位换算回关节角再规划。"""

FINGERS = ("thumb", "index", "mid", "ring", "pinky")
MAX_GAIN = 2.0
DEFAULT_GAINS = {
    "thumb_rota_block_joint": 1., "thumb_rotaback_joint2": 1.,
    "thumb_MCP_joint": 1.1, "thumb_PIP_joint": 1.,
}
for finger in FINGERS[1:]:
    DEFAULT_GAINS.update({
        f"{finger}_MCP_joint": 1.2 if finger == "index" else 1.1,
        f"{finger}_swing_joint": 1.,
        f"{finger}_PIP_joint": 1.1 if finger == "index" else 1.,
        f"{finger}_DIP_joint": {"index": 1.2, "pinky": .8}.get(finger, 1.),
    })


def compensation_settings(options=None, *, current=None):
    """Validate overrides against the current session or project defaults."""
    if options is None:
        options = {}
    if not isinstance(options, dict) or options.keys() - {"enabled", "fingers", "gains"}:
        raise ValueError("下发补偿参数无效")
    enabled = options.get("enabled", current["enabled"] if current else False)
    fingers = options.get("fingers", {})
    gains = options.get("gains", {})
    if (not isinstance(enabled, bool) or not isinstance(fingers, dict)
            or fingers.keys() - set(FINGERS) or not all(isinstance(v, bool) for v in fingers.values())):
        raise ValueError("下发补偿开关必须为布尔值，手指名称须有效")
    if not isinstance(gains, dict) or gains.keys() - DEFAULT_GAINS.keys():
        raise ValueError("下发补偿关节无效")
    for name, value in gains.items():
        if type(value) not in (int, float) or not 0 <= value <= MAX_GAIN:
            raise ValueError(f"{name} 倍率须在 0 到 {MAX_GAIN:g} 之间")
    base_fingers = current["fingers"] if current else dict.fromkeys(FINGERS, True)
    base_gains = current["gains"] if current else DEFAULT_GAINS
    return {"enabled": enabled, "fingers": {**base_fingers, **fingers}, "gains": {**base_gains, **gains}}


def active_gains(settings, side):
    if not settings["enabled"]:
        return {}
    return {f"{side}_hand_{name}": gain for name, gain in settings["gains"].items()
            if gain != 1. and settings["fingers"][name.split("_", 1)[0]]}
