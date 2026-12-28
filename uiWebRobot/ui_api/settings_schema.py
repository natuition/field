"""Settings shown on the phone.

Same settings, bounds and labels as `setting_page.py`, which stays the only code
that writes config.py. tests/ui_api checks that both lists match.
"""

CHECKBOX = "checkbox"
RADIO = "radio"
SLIDER = "slider"
SELECT = "select"


def _checkbox(name, label, key):
    return {"id": name, "type": CHECKBOX, "label": label, "key": key}


def _slider(name, label, key, minimum, maximum, step):
    return {"id": name, "type": SLIDER, "label": label, "key": key,
            "min": minimum, "max": maximum, "step": step}


GROUPS = [
    {"id": "demo", "label": "Demonstration:", "items": [
        _checkbox("demo_mode", "Activate demo mode", "ALLOW_DEMO_PAUSES"),
        _checkbox("instruction_path", "Display instruction path", "DISPLAY_INSTRUCTION_PATH"),
    ]},
    {"id": "nav", "label": "Navigation:", "items": [
        {"id": "zig_zag", "type": RADIO, "label": "Zig zag", "key": "FORWARD_BACKWARD_PATH",
         "group": "path", "group_label": "Choice of path:"},
        {"id": "spiral", "type": RADIO, "label": "Spiral", "key": "BEZIER_PATH",
         "group": "path", "group_label": "Choice of path:"},
        _slider("sides_interval", "Sides interval", "SPIRAL_SIDES_INTERVAL", 0, 3000, 5),
        _checkbox("bad_gps", "Stop if bad GPS", "ALLOW_GPS_BAD_QUALITY_STOP"),
        _checkbox("leaving_protection", "Stop if out of zone", "ALLOW_FIELD_LEAVING_PROTECTION"),
        _slider("leaving_protection_distance", "Max distance before stop",
                "LEAVING_PROTECTION_DISTANCE_MAX", 1000, 10000, 500),
    ]},
    {"id": "detec", "label": "Detection:", "items": [
        _slider("periph", "Peripheral threshold", "PERIPHERY_CONFIDENCE_THRESHOLD", 0.1, 0.9, 0.1),
        _slider("precise", "Precise threshold", "PRECISE_CONFIDENCE_THRESHOLD", 0.1, 0.9, 0.1),
    ]},
    {"id": "weeding_technique", "label": "Weeding technique parameter:", "items": [
        _slider("extraction_z", "Extraction depth", "EXTRACTION_Z", 10, 50, 1),
    ]},
    {"id": "other", "label": "Other", "items": [
        {"id": "language", "type": SELECT, "label": "Language:", "key": "UI_LANGUAGE"},
    ]},
]


def items():
    return [item for group in GROUPS for item in group["items"]]


def describe(values, languages):
    """Schema with the current values, ready for the page."""
    groups = []
    for group in GROUPS:
        described = []
        for item in group["items"]:
            entry = {k: v for k, v in item.items() if k != "key"}
            entry["value"] = values[item["id"]]
            if item["type"] == SELECT:
                entry["options"] = list(languages)
            described.append(entry)
        groups.append({"id": group["id"], "label": group["label"], "items": described})
    return groups


def merge(current, changes, languages):
    """Checks the changes and returns every value. Raises ValueError with a reason."""
    known = {item["id"]: item for item in items()}
    merged = dict(current)
    for name, value in changes.items():
        if name not in known:
            raise ValueError("unknown setting: {}".format(name))
        item = known[name]
        if item["type"] in (CHECKBOX, RADIO):
            if not isinstance(value, bool):
                raise ValueError("{} must be true or false".format(name))
        elif item["type"] == SLIDER:
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError("{} must be a number".format(name))
            if not item["min"] <= value <= item["max"]:
                raise ValueError("{} must be between {} and {}".format(name, item["min"], item["max"]))
            if isinstance(item["step"], int):
                if value != int(value):
                    raise ValueError("{} must be a whole number".format(name))
                value = int(value)
        elif value not in languages:
            raise ValueError("unsupported language")
        merged[name] = value
    paths = [merged[item["id"]] for item in items() if item.get("group") == "path"]
    if ("zig_zag" in changes or "spiral" in changes) and paths.count(True) != 1:
        raise ValueError("choose exactly one path")
    return merged
