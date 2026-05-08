from __future__ import annotations
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple
from config import ROW_DELTA, COL_DELTA


@dataclass
class Cell:

    walls: List[int] = field(default_factory=lambda: [-1, -1, -1, -1])
    visited: bool = False
    visits: int = 0


class MazeMap:

    def __init__(self, grid_n: int):
        self.gridN = int(grid_n)
        self.cells: List[List[Cell]] = [[Cell() for _ in range(self.gridN)] for _ in range(self.gridN)]

    def reset(self):
        self.cells = [[Cell() for _ in range(self.gridN)] for _ in range(self.gridN)]

    def inBounds(self, rr: int, cc: int) -> bool:
        return 0 <= rr < self.gridN and 0 <= cc < self.gridN

    def neighbor(self, rr: int, cc: int, d: int) -> Tuple[int, int]:
        return rr + ROW_DELTA[d], cc + COL_DELTA[d]

    def cell(self, rr: int, cc: int) -> Cell:
        return self.cells[rr][cc]

    def markEntered(self, rr: int, cc: int):
        if not self.inBounds(rr, cc):
            return
        c = self.cell(rr, cc)
        c.visited = True
        c.visits += 1

    def setWall(self, rr: int, cc: int, d: int, flag: int):
        if not self.inBounds(rr, cc):
            return
        cur = self.cells[rr][cc].walls[d]
        if cur == flag:
            return
        self.cells[rr][cc].walls[d] = int(flag)
        nr, nc = self.neighbor(rr, cc, d)
        if self.inBounds(nr, nc):
            self.cells[nr][nc].walls[(d + 2) % 4] = int(flag)

    def applyObservation(self, rr: int, cc: int, heading: int, front_left_right: Sequence[Optional[bool]]):

        if not self.inBounds(rr, cc):
            return
        dirs = [heading, (heading + 3) % 4, (heading + 1) % 4]
        for flag, d in zip(front_left_right[:3], dirs):
            if flag is None:
                continue
            self.setWall(rr, cc, d, 1 if flag else 0)

    def wall(self, rr: int, cc: int, d: int) -> int:
        if not self.inBounds(rr, cc):
            return 1
        return self.cells[rr][cc].walls[d]

    def visited(self, rr: int, cc: int) -> bool:
        return self.inBounds(rr, cc) and self.cells[rr][cc].visited

    def allCellsVisited(self) -> bool:
        return all(c.visited for row in self.cells for c in row)

    def snapshot(self) -> List[List[Dict]]:
        out: List[List[Dict]] = []
        for rr in range(self.gridN):
            row = []
            for cc in range(self.gridN):
                c = self.cells[rr][cc]
                row.append({
                    "walls": list(c.walls),
                    "visited": bool(c.visited),
                    "visits": int(c.visits),
                })
            out.append(row)
        return out
