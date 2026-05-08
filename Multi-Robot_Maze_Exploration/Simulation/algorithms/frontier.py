from collections import deque

CONFLICT_COOLDOWN_S: float = 5.0

class FrontierPlanner:

    def __init__(self, api):

        self.api = api
        self.planDirs = []
        self.pending = None
        self.done = False
        self.claimedFrontier = None
        self.planReservation = None
        self.planCells = ()
        self.planConflictInfo = None
        self._yieldConflictWindow = 1
        self._minTrimProgress = 1
        self._conflictCooldownSeconds = CONFLICT_COOLDOWN_S
        self._conflictCooldowns = {}

    def _frontierEdges(self):

        n = self.api.gridN()
        out = []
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

        q = deque([start])
        parent = {start: None}
        dist = {start: 0}

        while q:
            v = q.popleft()
            vr, vc = v
            for d in self.api.dirs():
                if self.api.wall(vr, vc, d) != 0:
                    continue
                nr, nc = self.api.neighbor(vr, vc, d)
                if not self.api.inBounds(nr, nc):
                    continue
                if not self.api.visited(nr, nc):
                    continue
                u = (nr, nc)
                if u in parent:
                    continue
                parent[u] = (v, d)
                dist[u] = dist[v] + 1
                q.append(u)
        return parent, dist

    def _reconstructDirs(self, parent, target):

        dirs = []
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

        conflicts = [c for c in self.api.reservationConflicts(cells) if c.get("owner") != self.api.robotId()]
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

        if not self._conflictCooldowns:
            return
        now = self.api.time()
        expired = [cell for cell, expiry in self._conflictCooldowns.items() if expiry <= now]
        for cell in expired:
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

        if not dirs:
            return dirs, False, False
        if not conflictInfo:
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

        parent, dist = self._bfsOverVisitedOpen(startCell)
        self._pruneConflictCooldowns()

        best = None
        fallback = None
        for src, dToFrontier, frontierCell in frontiers:
            if src not in dist:
                continue
            dirsToSrc = self._reconstructDirs(parent, src)
            fullDirs = dirsToSrc + [dToFrontier]
            cellsPath = self._cellsFromDirs(startCell, fullDirs)
            conflictInfo = self._pathConflicts(cellsPath)
            cooldownHit = self._cooldownHitOnPath(cellsPath)
            if cooldownHit is not None:
                idxCooldown, cooldownCell = cooldownHit
                cooldownInfo = {"index": idxCooldown, "cell": cooldownCell, "reason": "cooldown"}
                if conflictInfo is None or idxCooldown <= int(conflictInfo.get("index", idxCooldown)):
                    conflictInfo = cooldownInfo
            cand = (dist[src], fullDirs, frontierCell, conflictInfo)
            if self.api.isFrontierClaimed(frontierCell):
                if fallback is None or cand[0] < fallback[0]:
                    fallback = cand
                continue
            if conflictInfo is not None:
                if fallback is None or cand[0] < fallback[0]:
                    fallback = cand
                continue
            if best is None or cand[0] < best[0]:
                best = cand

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
            self.api.logDebug(
                "[FRONTIER] Holding at {} but keeping claim on {}".format(
                    currentCell, self.claimedFrontier
                )
            )
        self.planDirs = []
        self.pending = None
        self.planConflictInfo = conflictInfo
        if conflictInfo and conflictInfo.get("cell"):
            reason = conflictInfo.get("reason")
            if reason not in ("remoteRobot", "reservation"):
                self._markConflictCooldown(conflictInfo.get("cell"))
        self._releasePlanReservation(reason=reason)
        if conflictInfo:
            template = logTemplate or "[FRONTIER] Holding at {} waiting for conflict at {}"
            self.api.logDebug(template.format(currentCell, conflictInfo.get("cell")))

    def _cellsFromPlan(self, startCell):

        dirs = []
        if self.pending is not None:
            dirs.append(self.pending)
        dirs.extend(self.planDirs)
        cells = [startCell]
        rr, cc = startCell
        for d in dirs:
            rr, cc = self.api.neighbor(rr, cc, d)
            cells.append((rr, cc))
        return cells

    def _reservePlanCells(self, cells):

        if len(cells) <= 1:
            self._releasePlanReservation()
            return True
        ttl = self.api.reservationTtl(len(cells) - 1)
        intent = "frontierPath-{}-{}".format(self.api.robotId(), len(cells) - 1)
        token = self.api.reservePath(cells, intent=intent, ttl=ttl)
        if token is None:
            return False
        self.planReservation = token
        self.planCells = tuple(cells)
        return True

    def _syncPlanReservation(self, currentCell):

        if self.planReservation is None or not self.planCells:
            return True
        if currentCell == self.planCells[0]:
            return True
        if currentCell in self.planCells:
            idx = self.planCells.index(currentCell)
            remaining = self.planCells[idx:]
            self._releasePlanReservation(reason="advanced")
            return self._reservePlanCells(list(remaining))
        self._releasePlanReservation(reason="desync")
        return True

    def step(self):

        if self.done or self.api.isBusy():
            return

        r, c, heading = self.api.pose()
        cur = (r, c)
        hasPlan = self.pending is not None or bool(self.planDirs)
        if self.planReservation:
            if not self._syncPlanReservation(cur):
                self.api.logDebug("[FRONTIER] Waiting for reservation")
                return
        elif hasPlan:
            cells = self._cellsFromPlan(cur)
            if not self._reservePlanCells(cells):
                self.api.logDebug("[FRONTIER] Waiting for reservation")
                return
        else:
            self._releasePlanReservation()

        if self.claimedFrontier and cur == self.claimedFrontier:
            self.api.releaseFrontier(self.claimedFrontier)
            self.claimedFrontier = None

        if self.pending is not None:
            d = self.pending
            if heading != d:
                self.api.turnToHeading(d)
                return

            remainingCells = self._cellsFromPlan(cur)
            conflict = self._pathConflicts(remainingCells)
            if conflict:
                idx = max(0, int(conflict.get("index", 0)))
                window = max(1, int(self._yieldConflictWindow))
                if idx <= window:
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
            self.api.logDebug("[FRONTIER] Step dir {} from {}".format(d, cur))
            self.pending = None
            return

        if not self.planDirs:
            self.planConflictInfo = None
            plan = self._chooseFrontierPlan(cur)
            if plan is None:
                self.done = True
                self.api.stop()
                self.api.logInfo("=== FRONTIER: Exploration complete (coverage) ===")
                if self.claimedFrontier is not None:
                    self.api.releaseFrontier(self.claimedFrontier)
                    self.claimedFrontier = None
                self._releasePlanReservation()
                return
            dirs, targetFrontier, conflictInfo = plan
            dirs, trimmed, holding = self._enforceConflictWindow(dirs, conflictInfo)
            if trimmed and not holding and len(dirs) <= self._minTrimProgress:
                trimmedLen = len(dirs)
                holding = True
                dirs = []
                self.api.logDebug(
                    "[FRONTIER] Holding instead of trimming to {} step(s) due to conflict at {}".format(
                        trimmedLen,
                        conflictInfo.get("cell") if conflictInfo else None,
                    )
                )
            if holding:
                self._enterHoldState(cur, conflictInfo, reason="yield", releaseClaim=False)
                return
            if trimmed and conflictInfo:
                self.api.logDebug(
                    "[FRONTIER] Trimming plan to avoid conflict at {} ({} steps)".format(
                        conflictInfo.get("cell"), conflictInfo.get("index")
                    )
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
            self.planDirs = dirs
            self.planConflictInfo = conflictInfo if conflictInfo else None
            self._releasePlanReservation(reason="replan")
            if not self._reservePlanCells(self._cellsFromPlan(cur)):
                self.api.logDebug("[FRONTIER] Waiting for reservation")
                return
            self.api.logDebug("[FRONTIER] New plan len={} from {}".format(len(self.planDirs), cur))

        dNext = self.planDirs.pop(0)
        self.pending = dNext
        if heading != dNext:
            self.api.turnToHeading(dNext)
