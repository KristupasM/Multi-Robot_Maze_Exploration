from __future__ import annotations
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple
from .config import MapConfig


NORTH: int = 0
EAST: int = 1
SOUTH: int = 2
WEST: int = 3
DIRECTIONS: Tuple[int, int, int, int] = (NORTH, EAST, SOUTH, WEST)

n, e, s, w = NORTH, EAST, SOUTH, WEST
dirs = DIRECTIONS


@dataclass
class Cell:

    walls: List[int] = field(default_factory=lambda: [-1, -1, -1, -1])
    visited: bool = False
    visits: int = 0


class MazeMap:

    def __init__(self, cfg: MapConfig) -> None:

        self.cfg: MapConfig = cfg
        self.size: int = cfg.gridSize
        self._grid: List[List[Cell]] = [
            [Cell() for _ in range(self.size)] for _ in range(self.size)
        ]
        self._initBoundaryWalls()


    def inBounds(self, row: int, col: int) -> bool:

        return 0 <= row < self.size and 0 <= col < self.size

    def getDirections(self) -> Tuple[int, int, int, int]:

        return DIRECTIONS

    def getNeighbor(self, row: int, col: int, direction: int) -> Tuple[int, int]:

        deltaRow = {NORTH: +1, EAST: 0, SOUTH: -1, WEST: 0}
        deltaCol = {NORTH: 0, EAST: +1, SOUTH: 0, WEST: -1}
        return row + deltaRow[direction], col + deltaCol[direction]

    def getCell(self, row: int, col: int) -> Cell:

        return self._grid[row][col]

    neighbor = getNeighbor
    cell = getCell


    def setWall(self, row: int, col: int, side: int, value: int) -> None:

        if not self.inBounds(row, col):
            return
        targetCell = self.getCell(row, col)
        targetCell.walls[side] = value

        neighborRow, neighborCol = self.getNeighbor(row, col, side)
        oppositeSide = (side + 2) % 4
        if self.inBounds(neighborRow, neighborCol):
            self.getCell(neighborRow, neighborCol).walls[oppositeSide] = value

    def applyObservation(
        self,
        row: int,
        col: int,
        heading: int,
        wallsFrontLeftRight: Tuple[Optional[bool], Optional[bool], Optional[bool]],
    ) -> None:

        def localToAbsoluteDirection(localSide: int) -> int:
            if localSide == 0:
                return heading
            if localSide == 1:
                return (heading + 3) % 4
            if localSide == 2:
                return (heading + 1) % 4
            raise ValueError(f"Invalid local side index: {localSide}")

        for sensorIndex, observation in enumerate(wallsFrontLeftRight):
            if observation is None:
                continue
            absoluteDirection = localToAbsoluteDirection(sensorIndex)
            self.setWall(row, col, absoluteDirection, 1 if observation else 0)


    def markEntered(self, row: int, col: int) -> None:

        if not self.inBounds(row, col):
            return
        targetCell = self.getCell(row, col)
        targetCell.visited = True
        targetCell.visits += 1

    def importRemoteCell(
        self,
        row: int,
        col: int,
        walls: Optional[List[int]] = None,
        visits: Optional[int] = None,
        visited: Optional[bool] = None,
    ) -> None:

        if not self.inBounds(row, col):
            return
        if walls is not None:
            for side, wallValue in enumerate(walls):
                if wallValue not in (0, 1):
                    continue
                self.setWall(row, col, side, wallValue)
        targetCell = self.getCell(row, col)
        if visits is not None and visits > targetCell.visits:
            targetCell.visits = visits
        if visited or (visits is not None and visits > 0):
            targetCell.visited = True


    def totalCells(self) -> int:

        return self.size * self.size

    def visitedCells(self) -> int:

        return sum(1 for row in self._grid for cell in row if cell.visited)

    def allCellsVisited(self) -> bool:

        return self.visitedCells() >= self.totalCells()


    def snapshot(self) -> Dict:

        return {
            "config": self.cfg,
            "cells": [
                [cell.__dict__.copy() for cell in row] for row in self._grid
            ],
        }


    def _initBoundaryWalls(self) -> None:

        for row in range(self.size):
            for col in range(self.size):
                for direction in DIRECTIONS:
                    neighborRow, neighborCol = self.getNeighbor(row, col, direction)
                    if not self.inBounds(neighborRow, neighborCol):
                        self.setWall(row, col, direction, 1)
