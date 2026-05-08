from __future__ import annotations
import time
from typing import TYPE_CHECKING, Dict, List, Optional, Tuple
from config import CONFLICT_COOLDOWN_S, DIRS, RESERVATION_TTL_S
if TYPE_CHECKING:
    from controller import RealController


class RealRobotAPI:
    # API exposing real-robot state and actions to frontier planners.

    def __init__(self, controller: "RealController", robot_id: int):
        self.controller = controller
        self._robotId = int(robot_id)

    def robotId(self):
        return self._robotId

    def pose(self):
        st = self.controller.robots[self._robotId]
        return st.cell[0], st.cell[1], st.heading

    def time(self):
        return time.time()

    def cell(self):
        return self.controller.robots[self._robotId].cell

    def isBusy(self):
        st = self.controller.robots[self._robotId]
        return st.busy or st.pendingSeq is not None

    def gridN(self):
        return self.controller.gridN

    def dirs(self):
        return DIRS

    def inBounds(self, rr: int, cc: int):
        return self.controller.map.inBounds(rr, cc)

    def neighbor(self, rr: int, cc: int, d: int):
        return self.controller.map.neighbor(rr, cc, d)

    def wall(self, rr: int, cc: int, d: int):
        return self.controller.map.wall(rr, cc, d)

    def visited(self, rr: int, cc: int):
        return self.controller.map.visited(rr, cc)

    def allCellsVisited(self):
        return self.controller.map.allCellsVisited()

    def reservePath(self, cells, intent=None, ttl=None):
        return self.controller.reserveCells(self._robotId, cells, intent=intent, ttl=ttl)

    def releaseReservation(self, token, reason="done"):
        self.controller.releaseReservation(token)

    def reservationTtl(self, steps=1):
        return RESERVATION_TTL_S * max(1, int(steps))

    def reservationConflicts(self, cells):
        return self.controller.reservationConflicts(cells)

    def activeReservations(self):
        return self.controller.ledger.snapshot()

    def remoteRobotCells(self):
        return self.controller.remoteRobotCells(exclude=self._robotId)

    def logDebug(self, msg: str):
        self.controller.log("DEBUG", self._robotId, msg)

    def logInfo(self, msg: str):
        self.controller.log("INFO", self._robotId, msg)

    def stop(self):
        self.controller.sendStop(self._robotId)

    def turnToHeading(self, targetHeading: int):
        self.controller.requestTurn(self._robotId, int(targetHeading) % 4)

    def driveOneCell(self):
        return self.controller.requestDrive(self._robotId, 1)

    def claimFrontier(self, cell):
        return self.controller.claimFrontier(self._robotId, cell)

    def releaseFrontier(self, cell):
        self.controller.releaseFrontier(self._robotId, cell)

    def isFrontierClaimed(self, cell):
        return self.controller.isFrontierClaimed(self._robotId, cell)


class FrontierPlanner:

    def __init__(self, api: "RealRobotAPI"):
        self.api = api
        self.pending: Optional[int] = None
        self.done = False
        self.claimedFrontier: Optional[Tuple[int, int]] = None
        self.planReservation: Optional[str] = None
        self.planCells: Tuple[Tuple[int, int], ...] = ()
        self.planConflictInfo: Optional[Dict] = None
        self._yieldConflictWindow = 1
        self._minTrimProgress = 1
        self._conflictCooldownSeconds = CONFLICT_COOLDOWN_S
        self._conflictCooldowns: Dict[Tuple[int, int], float] = {}
        self._lastNoPlanLogAt = 0.0
        self._lastHoldLogAt = 0.0
        self.planDirs: List[int] = []

    def _frontierEdges(self):
        out = []
        n = self.api.gridN()
        for rr in range(n):
            for cc in range(n):
                if not self.api.visited(rr, cc):
                    continue
                for d in self.api.dirs():
                    if self.api.wall(rr, cc, d) == 1:
                        continue
                    nr, nc = self.api.neighbor(rr, cc, d)
                    if not self.api.inBounds(nr, nc):
                        continue
                    if not self.api.visited(nr, nc):
                        out.append(((rr, cc), d, (nr, nc)))
        return out

    def _bfsOverVisitedOpen(self, start):

        q = [start]
        parent = {start: None}
        dist = {start: 0}
        qi = 0
        while qi < len(q):
            vr, vc = q[qi]
            qi += 1
            for d in self.api.dirs():

                if self.api.wall(vr, vc, d) == 1:
                    continue
                nr, nc = self.api.neighbor(vr, vc, d)
                if not self.api.inBounds(nr, nc):
                    continue
                if not self.api.visited(nr, nc):
                    continue
                u = (nr, nc)
                if u in parent:
                    continue
                parent[u] = ((vr, vc), d)
                dist[u] = dist[(vr, vc)] + 1
                q.append(u)
        return parent, dist

    def _reconstructDirs(self, parent, target):
        dirs: List[int] = []
        cur = target
        while parent[cur] is not None:
            prev, d = parent[cur]
            dirs.append(d)
            cur = prev
        dirs.reverse()
        return dirs

    def _cellsFromDirs(self, startCell, dirs):
        cells = [startCell]
        rr, cc = startCell
        for d in dirs:
            rr, cc = self.api.neighbor(rr, cc, d)
            cells.append((rr, cc))
        return cells

    def _pathConflicts(self, cells):
        conflicts = [c for c in self.api.reservationConflicts(cells) if c.get("owner") != str(self.api.robotId())]
        conflictCells = set()
        for entry in conflicts:
            for cell in entry.get("cells", []) or []:
                if isinstance(cell, (list, tuple)) and len(cell) == 2:
                    conflictCells.add((int(cell[0]), int(cell[1])))
        remoteCells = set(self.api.remoteRobotCells())

        blockIdx = None
        blockCell = None
        blockReason = None

        def consider(cell, idx, reason):
            nonlocal blockIdx, blockCell, blockReason
            if blockIdx is None or idx < blockIdx:
                blockIdx = idx
                blockCell = cell
                blockReason = reason

        for idx, cell in enumerate(cells[1:], start=1):
            if cell in conflictCells:
                consider(cell, idx, "reservation")
            if cell in remoteCells:
                consider(cell, idx, "remoteRobot")
            if blockIdx == 1:
                break

        if blockIdx is not None:
            return {"index": blockIdx, "cell": blockCell, "reason": blockReason}
        return None

    def _pruneConflictCooldowns(self):
        now = self.api.time()
        for cell in [c for c, expiry in self._conflictCooldowns.items() if expiry <= now]:
            self._conflictCooldowns.pop(cell, None)

    def _markConflictCooldown(self, cell):
        if not cell:
            return
        cellKey = tuple(cell)
        self._pruneConflictCooldowns()
        self._conflictCooldowns[cellKey] = self.api.time() + self._conflictCooldownSeconds

    def _cooldownHitOnPath(self, cells):
        if not cells:
            return None
        self._pruneConflictCooldowns()
        for idx, cell in enumerate(cells[1:], start=1):
            if tuple(cell) in self._conflictCooldowns:
                return idx, tuple(cell)
        return None

    def _enforceConflictWindow(self, dirs, conflictInfo):
        if not dirs or not conflictInfo:
            return dirs, False, False
        idx = max(0, int(conflictInfo.get("index", 0)))
        window = max(0, int(self._yieldConflictWindow))
        reason = conflictInfo.get("reason")
        if reason == "cooldown" and idx > 0:
            allowSteps = 0
        else:
            allowSteps = max(0, idx - window)
        if allowSteps == 0:
            return [], True, True
        if allowSteps >= len(dirs):
            return dirs, False, False
        return dirs[:allowSteps], True, False

    def _chooseFrontierPlan(self, startCell):
        frontiers = self._frontierEdges()
        if not frontiers:
            return None

        _, _, curHeading = self.api.pose()
        parent, dist = self._bfsOverVisitedOpen(startCell)
        self._pruneConflictCooldowns()

        def candKey(d: int, fullDirs: list) -> tuple:
            firstDir = fullDirs[0] if fullDirs else curHeading
            turnDelta = (firstDir - curHeading) % 4
            turnCost = min(turnDelta, 4 - turnDelta)
            return (d, turnCost)

        best = None
        bestKey = None
        fallback = None
        fallbackKey = None
        for src, dToFrontier, frontierCell in frontiers:
            if src not in dist:
                continue
            dirsToSrc = self._reconstructDirs(parent, src)
            fullDirs = dirsToSrc + [dToFrontier]
            cellsPath = self._cellsFromDirs(startCell, fullDirs)
            conflictInfo = self._pathConflicts(cellsPath)
            cooldownHit = self._cooldownHitOnPath(cellsPath)
            if cooldownHit is not None:
                idxCd, cdCell = cooldownHit
                cooldownInfo = {"index": idxCd, "cell": cdCell, "reason": "cooldown"}
                if conflictInfo is None or idxCd <= int(conflictInfo.get("index", idxCd)):
                    conflictInfo = cooldownInfo

            cand = (dist[src], fullDirs, frontierCell, conflictInfo)
            key = candKey(dist[src], fullDirs)
            if self.api.isFrontierClaimed(frontierCell):
                if fallback is None or key < fallbackKey:
                    fallback = cand
                    fallbackKey = key
                continue
            if conflictInfo is not None:
                if fallback is None or key < fallbackKey: 
                    fallback = cand
                    fallbackKey = key
                continue
            if best is None or key < bestKey:
                best = cand
                bestKey = key

        chosen = best or fallback
        if chosen is None:
            return None
        _, dirsFull, frontierCell, conflictInfo = chosen
        return dirsFull, frontierCell, conflictInfo

    def _releasePlanReservation(self, reason="done"):
        if self.planReservation is None:
            self.planCells = ()
            return
        self.api.releaseReservation(self.planReservation, reason=reason)
        self.planReservation = None
        self.planCells = ()

    def _enterHoldState(self, currentCell, conflictInfo, reason="yield", logTemplate=None, releaseClaim=True):
        if releaseClaim and self.claimedFrontier is not None:
            self.api.releaseFrontier(self.claimedFrontier)
            self.claimedFrontier = None
        elif self.claimedFrontier is not None:
            now = self.api.time()
            if now - self._lastHoldLogAt > 1.0:
                self.api.logDebug(f"[FRONTIER] Holding at {currentCell} but keeping claim on {self.claimedFrontier}")
                self._lastHoldLogAt = now
        self.planDirs = []
        self.pending = None
        self.planConflictInfo = conflictInfo
        if conflictInfo and conflictInfo.get("cell"):
            reason0 = conflictInfo.get("reason")
            if reason0 not in ("remoteRobot", "reservation"):
                self._markConflictCooldown(conflictInfo.get("cell"))
        self._releasePlanReservation(reason=reason)
        if conflictInfo:
            now = self.api.time()
            if now - self._lastHoldLogAt > 1.0:
                template = logTemplate or "[FRONTIER] Holding at {} waiting for conflict at {}"
                self.api.logDebug(template.format(currentCell, conflictInfo.get("cell")))
                self._lastHoldLogAt = now

    def _cellsFromPlan(self, startCell):
        dirs = []
        if self.pending is not None:
            dirs.append(self.pending)
        dirs.extend(self.planDirs)
        return self._cellsFromDirs(startCell, dirs)

    def _reservePlanCells(self, cells):
        if len(cells) <= 1:
            self._releasePlanReservation()
            return True
        ttl = self.api.reservationTtl(len(cells) - 1)
        intent = f"frontierPath-{self.api.robotId()}-{len(cells) - 1}"
        token = self.api.reservePath(cells, intent=intent, ttl=ttl)
        if token is None:
            return False
        self.planReservation = token
        self.planCells = tuple(cells)
        return True

    def _syncPlanReservation(self, currentCell):
        if self.planReservation is None:
            return True
        remaining = self._cellsFromPlan(currentCell)
        self._releasePlanReservation(reason="resync")
        return self._reservePlanCells(remaining)

    def update(self):
        if self.done or self.api.isBusy():
            return

        r, c, heading = self.api.pose()
        cur = (r, c)

        if self.pending is not None:
            d = self.pending
            if heading != d:
                self.api.turnToHeading(d)
                return

            if not self._syncPlanReservation(cur):
                self.api.logDebug("[FRONTIER] Waiting for reservation resync")
                return

            conflict = self._pathConflicts(self._cellsFromPlan(cur))
            if conflict is not None:
                self._enterHoldState(
                    cur,
                    conflict,
                    reason="conflictRecheck",
                    logTemplate="[FRONTIER] Re-check holding at {} due to conflict at {}",
                    releaseClaim=False,
                )
                return

            if self.api.wall(r, c, d) == 1:
                self.planDirs = []
                self.pending = None
                self.planConflictInfo = None
                if self.claimedFrontier is not None:
                    self.api.releaseFrontier(self.claimedFrontier)
                    self.claimedFrontier = None
                self._releasePlanReservation(reason="blocked")
                return

            if not self.api.driveOneCell():
                return
            self.api.logDebug(f"[FRONTIER] Step dir {d} from {cur}")
            self.pending = None
            return

        if not self.planDirs:
            self.planConflictInfo = None
            plan = self._chooseFrontierPlan(cur)
            if plan is None:
                noFrontiers = not self._frontierEdges()
                if self.api.allCellsVisited() or noFrontiers:
                    self.done = True
                    self.api.stop()
                    if noFrontiers and not self.api.allCellsVisited():
                        self.api.logInfo("=== FRONTIER: Coverage complete (unreachable cells remain) ===")
                    else:
                        self.api.logInfo("=== FRONTIER: Coverage complete ===")
                    if self.claimedFrontier is not None:
                        self.api.releaseFrontier(self.claimedFrontier)
                        self.claimedFrontier = None
                    self._releasePlanReservation()
                    return

                now = self.api.time()
                if now - self._lastNoPlanLogAt > 1.0:
                    self.api.logInfo("=== FRONTIER: No reachable frontier in current map; holding ===")
                    self._lastNoPlanLogAt = now
                self._releasePlanReservation(reason="noPlan")
                self.planDirs = []
                self.pending = None
                self.planConflictInfo = None
                return

            dirs, targetFrontier, conflictInfo = plan
            dirs, trimmed, holding = self._enforceConflictWindow(dirs, conflictInfo)
            if trimmed and not holding and len(dirs) <= self._minTrimProgress:
                trimmedLen = len(dirs)
                holding = True
                dirs = []
                self.api.logDebug(
                    f"[FRONTIER] Holding instead of trimming to {trimmedLen} step(s) due to conflict at {conflictInfo.get('cell') if conflictInfo else None}"
                )
            if holding:
                self._enterHoldState(cur, conflictInfo, reason="yield", releaseClaim=False)
                return
            if trimmed and conflictInfo:
                self.api.logDebug(
                    f"[FRONTIER] Trimming plan to avoid conflict at {conflictInfo.get('cell')} ({conflictInfo.get('index')} steps)"
                )
            if self.claimedFrontier and self.claimedFrontier != targetFrontier:
                self.api.releaseFrontier(self.claimedFrontier)
                self.claimedFrontier = None
            if dirs and targetFrontier is not None:
                self.api.claimFrontier(targetFrontier)
                self.claimedFrontier = targetFrontier
            elif not dirs and targetFrontier is not None:
                self.api.releaseFrontier(targetFrontier)
                self.claimedFrontier = None

            self.planDirs = list(dirs)
            self.planConflictInfo = conflictInfo if conflictInfo else None
            self._releasePlanReservation(reason="replan")
            if not self._reservePlanCells(self._cellsFromPlan(cur)):
                self.api.logDebug("[FRONTIER] Waiting for reservation")
                return
            self.api.logDebug(f"[FRONTIER] New plan len={len(self.planDirs)} from {cur}")

        dNext = self.planDirs.pop(0)
        self.pending = dNext
        if heading != dNext:
            self.api.turnToHeading(dNext)
        else:
            if self.api.wall(r, c, dNext) == 1:
                self.pending = None
                self.planDirs = []
                self._releasePlanReservation(reason="blocked")
                return
            if self.api.driveOneCell():
                self.api.logDebug(f"[FRONTIER] Immediate step dir {dNext} from {cur}")
                self.pending = None
