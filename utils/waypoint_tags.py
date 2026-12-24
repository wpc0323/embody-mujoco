"""Shared helpers for user-facing waypoint labels (tags).

Waypoint ``name`` (W1, W2, ...) remains the internal, positional identifier.
``label`` is an editable, unique user-facing alias (for example ``起点`` or
``充电点``).  Legacy waypoint files without ``label`` fall back to ``name``.
"""
from __future__ import annotations

MAX_LABEL_LEN = 32


def normalize_label(value, *, field="label"):
    """Trim/collapse whitespace and validate a non-empty display label."""
    if value is None:
        raise ValueError(f"[waypoint] {field} must not be empty.")
    text = " ".join(str(value).split())
    if not text:
        raise ValueError(f"[waypoint] {field} must not be empty.")
    if len(text) > MAX_LABEL_LEN:
        raise ValueError(f"[waypoint] {field} is too long (max {MAX_LABEL_LEN} characters): {text!r}")
    if any(ord(ch) < 32 for ch in text):
        raise ValueError(f"[waypoint] {field} contains a control character.")
    return text


def label_lookup_key(value):
    """Case-insensitive lookup key; internal whitespace is already normalized."""
    return normalize_label(value).casefold()


def default_label_for_name(name):
    return normalize_label(name, field="name")


def normalize_waypoint(waypoint, index=0):
    """Return a shallow normalized copy with a valid name, x, y and label."""
    if not isinstance(waypoint, dict):
        raise ValueError(f"[waypoint] item {index} must be a mapping.")
    name = normalize_label(waypoint.get("name", f"W{index + 1}"), field="name")
    label = normalize_label(waypoint.get("label", name), field=f"label of {name}")
    out = {"name": name, "x": float(waypoint["x"]), "y": float(waypoint["y"]), "label": label}
    if waypoint.get("yaw") is not None:
        out["yaw"] = float(waypoint["yaw"])
    for optional in ("kind", "turn_deg", "clearance_m"):
        if waypoint.get(optional) is not None:
            out[optional] = waypoint[optional]
    return out


def normalize_waypoints(waypoints):
    """Normalize all waypoints and enforce unique names and case-insensitive unique labels."""
    out = [normalize_waypoint(item, i) for i, item in enumerate(waypoints or [])]
    names, lookup = set(), {}
    for wp in out:
        if wp["name"] in names:
            raise ValueError(f"[waypoint] duplicate waypoint name: {wp['name']!r}")
        names.add(wp["name"])
    for wp in out:
        # Label is looked up case-insensitively and shares the namespace with
        # names (typing either W2 or its label must resolve to exactly one point).
        for kind, value in (("name", wp["name"]), ("label", wp["label"])):
            key = value.casefold()
            owner = lookup.get(key)
            if owner is not None and owner != wp["name"]:
                raise ValueError(
                    f"[waypoint] {kind} {value!r} of {wp['name']} conflicts with {owner}; "
                    "names and labels must be unique (case-insensitive)."
                )
            lookup[key] = wp["name"]
    return out


def mujoco_site_slug(text):
    """Make a label usable as part of an ASCII/UTF-8 MuJoCo site name.

    Chinese letters, ASCII letters/digits and underscore/hyphen are retained;
    whitespace/punctuation becomes underscore.  Exact labels and coordinates
    are also stored in the sidecar waypoint-tags JSON, so this is a display
    identifier rather than the source of truth.
    """
    out = []
    for ch in str(text).strip():
        if ch.isalnum() or ch in "-_":
            out.append(ch)
        else:
            out.append("_")
    slug = "".join(out).strip("_")
    while "__" in slug:
        slug = slug.replace("__", "_")
    return slug or "tag"


def waypoint_site_name(name, label):
    return f"wp_{mujoco_site_slug(name)}__{mujoco_site_slug(label)}"
