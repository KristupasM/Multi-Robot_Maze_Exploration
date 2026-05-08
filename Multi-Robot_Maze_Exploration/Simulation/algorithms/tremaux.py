class TremauxPlanner:

    def __init__(self, api):

        self.api = api
        r, c, _ = api.pose()
        self.lastCell = (r, c)
        self.edgeCount = {}
        self.pending = None
        self.done = False

    def _incrementEdge(self, rr, cc, d):

        key = (rr, cc, d)
        self.edgeCount[key] = self.edgeCount.get(key, 0) + 1

    def _getEdgeCount(self, rr, cc, d):

        return self.edgeCount.get((rr, cc, d), 0)

    def _directionFromTo(self, a, b):

        ar, ac = a
        br, bc = b
        for d in self.api.dirs():
            nr, nc = self.api.neighbor(ar, ac, d)
            if (nr, nc) == (br, bc):
                return d
        return None

    def _hasFrontier(self):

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
                        return True
        return False

    def step(self):

        if self.done or self.api.isBusy():
            return

        r, c, heading = self.api.pose()
        cur = (r, c)

        if cur != self.lastCell:
            prev = self.lastCell
            dPrevToCur = self._directionFromTo(prev, cur)
            if dPrevToCur is not None:
                self._incrementEdge(prev[0], prev[1], dPrevToCur)
                back = (dPrevToCur + 2) % 4
                self._incrementEdge(cur[0], cur[1], back)
            self.lastCell = cur

        if not self._hasFrontier():
            self.done = True
            self.api.stop()
            self.api.logInfo("=== TREMAUX: Exploration complete (coverage) ===")
            return

        if self.pending is not None:
            d = self.pending
            if heading != d:
                self.api.turnToHeading(d)
                return

            if self.api.wall(r, c, d) == 1:
                self.pending = None
                return

            nr, nc = self.api.neighbor(r, c, d)
            if (nr, nc) in set(map(tuple, self.api.remoteRobotCells())):
                self.pending = None
                return

            if not self.api.driveOneCell():
                return
            self.api.logDebug("[TREMAUX] Move dir {} from {}".format(d, cur))
            self.pending = None
            return

        occupied = set(map(tuple, self.api.remoteRobotCells()))
        candidates = []
        for d in self.api.dirs():
            if self.api.wall(r, c, d) == 1:
                continue
            nr, nc = self.api.neighbor(r, c, d)
            if not self.api.inBounds(nr, nc):
                continue
            if (nr, nc) not in occupied:
                candidates.append((self._getEdgeCount(r, c, d), d))

        if not candidates:

            for d in self.api.dirs():
                if self.api.wall(r, c, d) == 1:
                    continue
                nr, nc = self.api.neighbor(r, c, d)
                if self.api.inBounds(nr, nc):
                    candidates.append((self._getEdgeCount(r, c, d), d))

        if not candidates:
            self.done = True
            self.api.stop()
            self.api.logInfo("=== TREMAUX: No moves available ===")
            return

        candidates.sort(key=lambda x: (x[0], x[1]))
        _, dBest = candidates[0]

        self.pending = dBest
        if heading != dBest:
            self.api.turnToHeading(dBest)
