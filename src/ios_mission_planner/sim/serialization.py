"""
Conversion of a simulation scenario to plain data and back.

A SimulationConfig is a tree of dataclasses holding numbers, arrays, tuples,
flags and an epoch. To store it next to a result, to send it to a server or
to write it by hand, it is turned into a tree of dictionaries, lists,
numbers and strings, which JSON and YAML can represent exactly; reading it
back rebuilds the same SimulationConfig. Together with the version of the
code, this is what makes a run reproducible: the scenario and its seed fix
every input of the simulation.

A scenario written by hand only needs the values that differ from the
reference mission; config_from_dict starts from the defaults, or from any
other base scenario, and replaces what the dictionary gives. A key that is
not a field of the scenario is an error, not a silent no-op, so that a typo
cannot leave a parameter at its default unnoticed.
"""

import copy
import dataclasses
import hashlib
import json
from datetime import datetime
from pathlib import Path

import numpy as np

from ios_mission_planner.sim.config import SimulationConfig


def _to_plain(value):
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return {f.name: _to_plain(getattr(value, f.name)) for f in dataclasses.fields(value)}
    if isinstance(value, np.ndarray):
        return [_to_plain(v) for v in value.tolist()]
    if isinstance(value, (list, tuple)):
        return [_to_plain(v) for v in value]
    if isinstance(value, datetime):
        return value.isoformat()
    if isinstance(value, (np.floating, float)):
        return float(value)
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, (np.bool_,)):
        return bool(value)
    return value


def config_to_dict(config):
    """
    Plain-data form of a scenario: nested dictionaries of lists, numbers,
    booleans, strings and None, with the epoch as an ISO 8601 string.

    Parameters
    ----------
    config : ios_mission_planner.sim.config.SimulationConfig

    Returns
    -------
    dict

    Author: Giovanni Facchinetti, 2026
    """

    return _to_plain(config)


def _convert(current, value, annotation, path):
    """Value of the type of a field, from its plain form."""

    if value is None:
        return None
    if isinstance(current, np.ndarray):
        array = np.array(value, dtype=float)
        if array.shape != current.shape:
            raise ValueError(f"{path}: expected shape {current.shape}, got {array.shape}")
        return array
    if isinstance(current, datetime) or annotation is datetime:
        return value if isinstance(value, datetime) else datetime.fromisoformat(str(value))
    if isinstance(current, tuple):
        return tuple(_plain_tuple_item(v) for v in value)
    if isinstance(current, bool) or annotation is bool:
        if not isinstance(value, (bool, np.bool_)):
            raise ValueError(f"{path}: expected true or false, got {value!r}")
        return bool(value)
    if isinstance(current, int) and annotation is int:
        if float(value) != int(value):
            raise ValueError(f"{path}: expected an integer, got {value!r}")
        return int(value)
    if isinstance(current, float) or annotation is float:
        return float(value)
    if isinstance(current, str) or annotation is str:
        return str(value)
    return value


def _plain_tuple_item(value):
    if isinstance(value, (list, tuple)):
        return tuple(_plain_tuple_item(v) for v in value)
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return float(value)
    return value


def _apply(target, data, path):
    if not isinstance(data, dict):
        raise ValueError(f"{path or 'scenario'}: expected a mapping, got {type(data).__name__}")

    fields = {f.name: f for f in dataclasses.fields(target)}
    for key, value in data.items():
        if key not in fields:
            known = ", ".join(sorted(fields))
            raise ValueError(f"{path + '.' if path else ''}{key}: not a parameter of the scenario (known: {known})")
        current = getattr(target, key)
        where = f"{path}.{key}" if path else key
        if dataclasses.is_dataclass(current):
            _apply(current, value, where)
        else:
            setattr(target, key, _convert(current, value, fields[key].type, where))


def config_from_dict(data, base=None):
    """
    Scenario from its plain-data form, complete or partial.

    Parameters
    ----------
    data : dict
        Values to set, nested as the dataclasses of the scenario. Missing
        entries keep the value of the base scenario.
    base : SimulationConfig, optional
        Scenario to start from; the reference mission by default. It is
        copied, not modified.

    Returns
    -------
    SimulationConfig

    Raises
    ------
    ValueError
        If a key is not a parameter of the scenario, or a value has the
        wrong shape or type.

    Author: Giovanni Facchinetti, 2026
    """

    config = copy.deepcopy(base) if base is not None else SimulationConfig()
    _apply(config, data or {}, "")
    return config


def config_hash(config):
    """
    Fingerprint of a scenario: the SHA-256 digest of its canonical JSON
    form, with sorted keys. Two scenarios with the same hash have the same
    parameters and the same seed, so with the same code they produce the
    same run; the server of the replay platform uses it as a cache key.

    Returns
    -------
    str
        64 hexadecimal digits.

    Author: Giovanni Facchinetti, 2026
    """

    text = json.dumps(config_to_dict(config), sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def load_config(path, base=None):
    """
    Read a scenario from a YAML or JSON file. The file holds either the
    scenario itself or a document with a "config" entry, as the scenario
    files of the gallery do (see ios_mission_planner.replay.cli).

    Author: Giovanni Facchinetti, 2026
    """

    import yaml

    text = Path(path).read_text(encoding="utf-8")
    data = yaml.safe_load(text) or {}
    if "config" in data and isinstance(data["config"], dict):
        data = data["config"]
    return config_from_dict(data, base)


def save_config(config, path):
    """
    Write a complete scenario as YAML, every parameter included.

    Author: Giovanni Facchinetti, 2026
    """

    import yaml

    Path(path).write_text(yaml.safe_dump(config_to_dict(config), sort_keys=False), encoding="utf-8")
    return Path(path)
