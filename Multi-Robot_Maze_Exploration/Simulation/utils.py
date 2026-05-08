from __future__ import annotations
from typing import Dict, Sequence

def parseArgs(argv: Sequence[str]) -> Dict[str, str]:

    parsed: Dict[str, str] = {}
    for item in argv:
        if "=" in item:
            key, value = item.split("=", 1)
            parsed[key.strip()] = value.strip()
        else:
            parsed[item.strip()] = "1"
    return parsed

__all__ = ["parseArgs"]