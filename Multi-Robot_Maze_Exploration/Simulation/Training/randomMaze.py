from __future__ import annotations
import argparse
import random
from dataclasses import dataclass, field
from typing import List, Tuple

@dataclass
class Cell:

    row: int
    col: int
    walls: dict = field(default_factory=lambda: {"N": True, "E": True, "S": True, "W": True})


class DepthFirstMaze:

    DIRS = {
        "N": (-1, 0, "S"),
        "S": (1, 0, "N"),
        "E": (0, 1, "W"),
        "W": (0, -1, "E"),
    }

    def __init__(self, rows: int = 8, cols: int = 8, seed: int | None = None):
        if rows <= 0 or cols <= 0:
            raise ValueError("rows and cols must be positive")
        self.rows = rows
        self.cols = cols
        self.random = random.Random(seed)
        self.grid: List[List[Cell]] = [[Cell(r, c) for c in range(cols)] for r in range(rows)]

    def generate(self):
        visited = set()
        stack: List[Cell] = []
        start = self.grid[0][0]
        stack.append(start)
        visited.add((start.row, start.col))

        while stack:
            current = stack[-1]
            neighbors = self._unvisitedNeighbors(current, visited)
            if not neighbors:
                stack.pop()
                continue
            direction, neighbor = self.random.choice(neighbors)
            self._removeWall(current, neighbor, direction)
            visited.add((neighbor.row, neighbor.col))
            stack.append(neighbor)

    def _unvisitedNeighbors(self, cell: Cell, visited: set[Tuple[int, int]]):
        out = []
        for direction, (dr, dc, opponent) in self.DIRS.items():
            nr, nc = cell.row + dr, cell.col + dc
            if 0 <= nr < self.rows and 0 <= nc < self.cols and (nr, nc) not in visited:
                out.append((direction, self.grid[nr][nc]))
        return out

    def _removeWall(self, a: Cell, b: Cell, direction: str):
        dr, dc, opposite = self.DIRS[direction]
        a.walls[direction] = False
        b.walls[opposite] = False

    def removeExtraWalls(self, n: int, rng: random.Random | None = None) -> int:

        if rng is None:
            rng = self.random
        candidates = []
        for r in range(self.rows):
            for c in range(self.cols):
                cell = self.grid[r][c]
                if c + 1 < self.cols and cell.walls["E"]:
                    candidates.append((r, c, "E"))
                if r + 1 < self.rows and cell.walls["S"]:
                    candidates.append((r, c, "S"))
        rng.shuffle(candidates)
        removed = 0
        for r, c, direction in candidates[:n]:
            dr, dc, opposite = self.DIRS[direction]
            self.grid[r][c].walls[direction] = False
            self.grid[r + dr][c + dc].walls[opposite] = False
            removed += 1
        return removed

    def asciiMap(self) -> str:
        lines: List[str] = []
        top_border = "+" + "+".join(["---" for _ in range(self.cols)]) + "+"
        lines.append(top_border)
        for r in range(self.rows):
            middle = "|"
            bottom = "+"
            for c in range(self.cols):
                cell = self.grid[r][c]
                middle += "   "
                middle += "|" if cell.walls["E"] else " "
                bottom += ("---+" if cell.walls["S"] else "   +")
            lines.append(middle)
            lines.append(bottom)
        return "\n".join(lines)


def parseArgs() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Generate a random maze and display it as ASCII art")
    parser.add_argument("--rows", type=int, default=8, help="Number of rows (default: 8)")
    parser.add_argument("--cols", type=int, default=8, help="Number of columns (default: 8)")
    parser.add_argument("--seed", type=int, default=None, help="Optional RNG seed for repeatable mazes")
    return parser.parse_args()


def main():
    args = parseArgs()
    maze = DepthFirstMaze(args.rows, args.cols, args.seed)
    maze.generate()
    print(maze.asciiMap())

if __name__ == "__main__":
    main()
