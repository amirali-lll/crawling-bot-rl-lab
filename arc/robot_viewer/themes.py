"""Validated dashboard colors: categorical slots and status roles by mode."""

THEMES = {
    "light": {
        "page": "#f9f9f9",
        "surface": "#ffffff",
        "primary": "#191919",
        "secondary": "#666666",
        "grid": "#e7e7e7",
        "baseline": "#c2c2c2",
        "border": "#d8d8d8",
        "series": {
            "x": "#257de0",
            "y": "#f47230",
            "z": "#00b894",
            "neutral": "#666666",
            "violet": "#6a4ce2",
        },
        "status": {
            "ok": "#0aac23",
            "warn": "#fbb315",
            "serious": "#f18a59",
            "fail": "#dc3c3d",
            "unknown": "#666666",
        },
    },
    "dark": {
        "page": "#0b0b0b",
        "surface": "#191919",
        "primary": "#efefef",
        "secondary": "#9c9c9c",
        "grid": "#303030",
        "baseline": "#474747",
        "border": "#474747",
        "series": {
            "x": "#338ced",
            "y": "#e76624",
            "z": "#00a888",
            "neutral": "#9c9c9c",
            "violet": "#9887ef",
        },
        "status": {
            "ok": "#0aac23",
            "warn": "#fbb315",
            "serious": "#f18a59",
            "fail": "#dc3c3d",
            "unknown": "#9c9c9c",
        },
    },
}

LIGHT_TO_ROLE = {
    "#d62728": "x",
    "#2ca02c": "y",
    "#1f77b4": "z",
    "#2ca02c": "y",
    "#e08a00": "warn",
    "#7b3fa0": "violet",
    "#c0392b": "fail",
    "#8c5bbf": "violet",
    "k": "neutral",
    "0.45": "unknown",
}
