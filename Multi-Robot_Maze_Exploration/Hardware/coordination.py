from __future__ import annotations
import socket
import time
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Dict, Iterable, List, Optional, Sequence, Tuple
from config import N
if TYPE_CHECKING:
    from frontier import FrontierPlanner


class ReservationLedger:
    #TTL-based ledger that tracks which robot has reserved which grid cells.

    def __init__(self, ttl_s: float):
        self.ttlS = float(ttl_s)
        self._next = 1
        self._entries: Dict[str, Dict] = {}

    def _now(self) -> float:
        return time.time()

    def _prune(self):
        now = self._now()
        for token in [k for k, v in self._entries.items() if v["expires"] <= now]:
            self._entries.pop(token, None)

    @staticmethod
    def _norm(cells: Iterable[Sequence[int]]) -> List[Tuple[int, int]]:
        out: List[Tuple[int, int]] = []
        seen = set()
        for cell in cells or ():
            if cell is None:
                continue
            key = (int(cell[0]), int(cell[1]))
            if key in seen:
                continue
            seen.add(key)
            out.append(key)
        return out

    def reserve(self, owner: str, cells: Iterable[Sequence[int]], intent: Optional[str] = None, ttl: Optional[float] = None) -> Optional[str]:
        # Reserve *cells* for *owner*, returning a token
        norm = self._norm(cells)
        if not norm:
            return None
        self._prune()
        token = intent or f"resv-{self._next}"
        if token in self._entries:
            token = f"resv-{owner}-{self._next}"
        self._next += 1
        self._entries[token] = {
            "owner": str(owner),
            "cells": norm,
            "expires": self._now() + (self.ttlS if ttl is None else float(ttl)),
        }
        return token

    def release(self, token: Optional[str]):
        if token is not None:
            self._entries.pop(token, None)

    def conflicts(self, cells: Iterable[Sequence[int]]) -> List[Dict]:
        self._prune()
        wanted = set(self._norm(cells))
        out = []
        for token, entry in self._entries.items():
            if wanted.intersection(entry["cells"]):
                out.append({"id": token, "owner": entry["owner"], "cells": list(entry["cells"])})
        return out

    def snapshot(self) -> Dict[str, Dict]:
        self._prune()
        return {
            token: {"owner": v["owner"], "cells": [list(c) for c in v["cells"]], "expires": v["expires"]}
            for token, v in self._entries.items()
        }


class FrontierClaimRegistry:
    # Claim registry that prevents two robots from targeting the same frontier.

    def __init__(self, ttl_s: float):
        self.ttlS = float(ttl_s)
        self._claims: Dict[Tuple[int, int], Dict] = {}

    def _now(self) -> float:
        return time.time()

    def _prune(self):
        now = self._now()
        for cell in [c for c, meta in self._claims.items() if meta.get("expires", now) <= now]:
            self._claims.pop(cell, None)

    def claim(self, owner: str, cell: Tuple[int, int]) -> float:
        self._prune()
        cell = (int(cell[0]), int(cell[1]))
        expiry = self._now() + self.ttlS
        self._claims[cell] = {"owner": str(owner), "expires": expiry}
        return expiry

    def release(self, owner: str, cell: Tuple[int, int]):
        self._prune()
        cell = (int(cell[0]), int(cell[1]))
        cur = self._claims.get(cell)
        if cur and cur.get("owner") == str(owner):
            self._claims.pop(cell, None)

    def isClaimed(self, cell: Tuple[int, int], requester: str) -> bool:
        self._prune()
        cur = self._claims.get((int(cell[0]), int(cell[1])))
        return bool(cur and cur.get("owner") != str(requester))

    def snapshot(self) -> Dict[str, Dict]:
        self._prune()
        return {f"{r},{c}": dict(meta) for (r, c), meta in self._claims.items()}


@dataclass
class RobotRuntimeState:
    # Per-robot state maintained by the central controller.
    # One instance exists for each robot ID.
    # All fields are updated by the controller as status packets arrive over TCP.

    robotId: int
    conn: Optional[socket.socket] = None
    connected: bool = False
    lastContact: float = 0.0
    cmdSeq: int = 0
    pendingSeq: Optional[int] = None
    pendingCmd: Optional[str] = None
    busy: bool = False
    cell: Tuple[int, int] = (0, 0)
    heading: int = N
    motionState: str = "IDLE"
    queueLen: int = 0
    enabled: bool = True
    lastStatus: Dict = field(default_factory=dict)
    lastBeams: Tuple[Optional[float], Optional[float], Optional[float]] = (None, None, None)
    planner: Optional["FrontierPlanner"] = None
    initialised: bool = False
    reservedToken: Optional[str] = None
    wantsStop: bool = False
    waitingSince: float = 0.0
    pendingMoveDest: Optional[Tuple[int, int]] = None
    poseCorrectionPending: bool = False
    correctionSetpose: bool = False

    def nextSeq(self) -> int:
        self.cmdSeq += 1
        return self.cmdSeq
