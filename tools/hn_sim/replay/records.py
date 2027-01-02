# SPDX-License-Identifier: Apache-2.0
"""Strict records for offline replay. Never coerce a boolean to a counter."""
import json
import math


def _unique(pairs):
    obj = {}
    for key, value in pairs:
        if key in obj:
            raise ValueError(f"duplicate evidence key {key!r}")
        obj[key] = value
    return obj


def _finite(text):
    n = float(text)
    if not math.isfinite(n):
        raise ValueError("non-finite evidence")
    return n


def loads(text):
    return json.loads(text, object_pairs_hook=_unique, parse_float=_finite, parse_constant=_finite)


def read(path):
    if path.is_symlink() or not path.is_file():
        raise ValueError(f"missing or indirect record {path}")
    return loads(path.read_bytes())


def equal(a, b):
    return json.dumps(a, sort_keys=True, allow_nan=False) == json.dumps(b, sort_keys=True, allow_nan=False)
