class DfsPlanner:

    def __init__(self, api):

        self.api = api
        r, c, _ = api.pose()
        self.stack = [(r, c)]
        self.pending = None
        self.done = False

    def _directionFromTo(self, a, b):

        ar, ac = a
        br, bc = b
        for d in self.api.dirs():
            nr, nc = self.api.neighbor(ar, ac, d)
            if (nr, nc) == (br, bc):
                return d
        return None

    def step(self):

        if self.done or self.api.isBusy():
            return

        r, c, heading = self.api.pose()
        cur = (r, c)

        if not self.stack:
            self.stack = [cur]
        elif self.stack[-1] != cur:
            if cur in self.stack:
                self.stack = self.stack[: self.stack.index(cur) + 1]
            else:
                self.stack = [cur]

        if self.pending is not None:
            kind, d, nxt = self.pending

            if heading != d:
                self.api.turnToHeading(d)
                return

            if self.api.wall(r, c, d) == 1:
                self.pending = None
                return

            if tuple(nxt) in set(map(tuple, self.api.remoteRobotCells())):
                self.pending = None
                return

            if not self.api.driveOneCell():
                return
            if kind == "forward":
                self.stack.append(nxt)
                self.api.logDebug("[DFS] Forward -> {} (stack size {})".format(nxt, len(self.stack)))
            else:
                if len(self.stack) > 1:
                    self.stack.pop()
                self.api.logDebug("[DFS] Backtrack -> {} (stack size {})".format(nxt, len(self.stack)))

            self.pending = None
            return

        occupied = set(map(tuple, self.api.remoteRobotCells()))
        for d in self.api.dirs():
            if self.api.wall(r, c, d) == 1:
                continue
            nr, nc = self.api.neighbor(r, c, d)
            if not self.api.inBounds(nr, nc):
                continue
            if not self.api.visited(nr, nc) and (nr, nc) not in occupied:
                self.pending = ("forward", d, (nr, nc))
                self.api.turnToHeading(d)
                return

        if len(self.stack) <= 1:
            self.done = True
            self.api.stop()
            self.api.logInfo("=== DFS: Exploration complete (coverage) ===")
            return

        prev = self.stack[-2]
        backDir = self._directionFromTo(cur, prev)
        if backDir is None:
            self.done = True
            self.api.stop()
            self.api.logInfo("=== DFS: Error: cannot backtrack ===")
            return

        self.pending = ("back", backDir, prev)
        self.api.turnToHeading(backDir)
