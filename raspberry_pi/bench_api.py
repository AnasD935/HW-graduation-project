"""Local calibration drafts and isolated bench API. This module never sends ROS commands."""
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
from ros.controller import DEFAULT,LIMITS,validate
from ros.mega_sim import simulate,MODES


def calibration(path):
    target=path.resolve().parent/"calibration.json"
    return dict(saved=target.exists(),settings=validate(json.loads(target.read_text())) if target.exists() else DEFAULT,
                limits=LIMITS, scenarios=MODES)


def update(path,route,payload):
    if not isinstance(payload,dict):
        raise ValueError("Invalid request")
    c=validate(payload.get("settings"))
    if route=="/api/bench":
        return simulate(payload.get("scenario"),c)
    if route!="/api/calibration":
        raise ValueError("Unknown action")
    target=path.resolve().parent/"calibration.json"
    with NamedTemporaryFile(mode="w",dir=target.parent,delete=False) as f:
        json.dump(c,f,indent=2)
    os.replace(f.name,target)
    return calibration(path)
