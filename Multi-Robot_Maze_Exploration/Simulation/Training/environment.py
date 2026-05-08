from __future__ import annotations
import random
import sys
from collections import Counter, deque
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Tuple
import numpy as np
from gymnasium import Env, spaces
PROJECT_ROOT = Path(__file__).resolve().parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.append(str(PROJECT_ROOT))

from randomMaze import DepthFirstMaze


DEFAULT_REWARD_WEIGHTS = {
    "step_penalty": -0.01,
    "drive_penalty": 0.0,
    "turn_penalty": -0.01,
    "wait_penalty": 0.0,
    "new_cell_reward": 0.1,
    "new_cell_reward_max": 1.0,
    "visited_cell_penalty": 0.0,
    "full_coverage_bonus": 5.0,
    "efficiency_bonus": 0.0,
    "collision_penalty": -0.1,
    "blocked_move_penalty": -0.1,
    "stationary_penalty": -0.01,
    "stationary_grace": 5,
    "frontier_shaping": 0.05,
    "shaping_gamma": 0.99,
}


@dataclass
class SimRobot:
    row: int
    col: int
    heading: int


class MultiRobotMazeEnv(Env):

    metadata = {"render_modes": ["ansi"]}
    ACTIONS = {0: "wait", 1: "forward", 2: "turn_left", 3: "turn_right"}

    def __init__(
        self,
        gridSize: int = 8,
        numRobots: int = 3,
        maxSteps: int = 512,
        seed: int | None = None,
        rewardWeights: Dict[str, float] | None = None,
        wallRemovalExtra: int = 0,
        trajectorySaveDir: str | None = None,
        curriculumActorName: str | None = None,
    ):

        if numRobots <= 0:
            raise ValueError("num_robots must be positive")
        self.gridSize = gridSize
        self.numRobots = numRobots
        self.maxSteps = maxSteps
        self._rng = random.Random(seed)
        self._np_rng = np.random.default_rng(seed)
        self._wallRemovalExtra: int = max(0, int(wallRemovalExtra))
        self._maze: DepthFirstMaze | None = None
        self._robots: List[SimRobot] = []
        self._visited = np.zeros((self.gridSize, self.gridSize), dtype=np.int32)
        self._stepCount = 0
        self._lastAscii = ""
        self._stepsStationary: List[int] = [0] * self.numRobots
        self._rewardWeights = {**DEFAULT_REWARD_WEIGHTS, **(rewardWeights or {})}
        self._trajectorySaveDir: str | None = trajectorySaveDir
        self._curriculumActorName: str | None = curriculumActorName
        self._trajectory: list = []
        self._mazeWallsSnapshot: list = []

        self._numJointActions: int = len(self.ACTIONS) ** self.numRobots
        self.action_space = spaces.Discrete(self._numJointActions)

        obsShape = (self.gridSize, self.gridSize, 6 + self.numRobots)
        self.observation_space = spaces.Dict({
            "obs": spaces.Box(low=0.0, high=1.0, shape=obsShape, dtype=np.float32),
            "action_mask": spaces.Box(
                low=0.0, high=1.0, shape=(self._numJointActions,), dtype=np.float32
            ),
        })

    def reset(self, *, seed: int | None = None, options: Dict | None = None):

        if seed is not None:
            self._rng.seed(seed)
            self._np_rng = np.random.default_rng(seed)

        try:
            import ray as _ray
            if _ray.is_initialized() and self._curriculumActorName:
                _ctrl = _ray.get_actor(self._curriculumActorName)
                self._wallRemovalExtra = _ray.get(_ctrl.get.remote())
        except Exception as e:
            print(f"[WARN] Could not fetch wall removal from curriculum actor: {e}")
        self._maze = DepthFirstMaze(self.gridSize, self.gridSize, seed=self._rng.randint(0, 1_000_000))
        self._maze.generate()
        if self._wallRemovalExtra > 0:
            self._maze.removeExtraWalls(self._wallRemovalExtra, self._rng)
        self._robots = self._spawn_robots()
        self._visited[:] = 0
        for robot in self._robots:
            self._visited[robot.row, robot.col] = 1
        self._stepCount = 0
        self._stepsStationary = [0] * self.numRobots
        self._lastAscii = self._ascii_render()
        self._mazeWallsSnapshot = self._snapshot_maze_walls()
        self._trajectory = [self._snapshot_step(actions=None, reward=0.0)]
        obs = self._collect_obs()
        info = {"coverage": self.coverage(), "ascii": self._lastAscii}
        return obs, info

    def step(self, action_vector):

        weights = self._rewardWeights
        reward = 0.0
        pendingMoves: Dict[int, Tuple[int, int]] = {}

        jointAction = int(np.asarray(action_vector).flat[0])
        actionArray = np.array(
            [(jointAction // (4 ** i)) % 4 for i in range(self.numRobots)],
            dtype=np.int64,
        )

        costBefore = self._global_assignment_cost() if weights["frontier_shaping"] != 0.0 else 0.0

        for idx, action in enumerate(actionArray):
            robot = self._robots[idx]
            if action == 2:  # turn left
                robot.heading = (robot.heading + 3) % 4
                reward += weights["turn_penalty"]
            elif action == 3:  # turn right
                robot.heading = (robot.heading + 1) % 4
                reward += weights["turn_penalty"]
            elif action == 1:  # forward
                pendingMoves[idx] = self._forward_target(robot)
                reward += weights["drive_penalty"]
            else:  # wait
                reward += weights["wait_penalty"]

        result = self._resolve_joint_action(
            pendingMoves,
            currentPositions=[(r.row, r.col) for r in self._robots],
        )
        for idx in result["wall_blocked"]:
            reward += weights["blocked_move_penalty"]
        for idx in result["robot_blocked"]:
            reward += weights["collision_penalty"]

        moved: set = set()
        for idx, (nr, nc) in result["approved"].items():
            self._robots[idx].row, self._robots[idx].col = nr, nc
            moved.add(idx)

        grace = int(weights.get("stationary_grace", 5))
        for idx in range(self.numRobots):
            if idx in moved:
                self._stepsStationary[idx] = 0
            else:
                self._stepsStationary[idx] += 1
                if self._stepsStationary[idx] > grace:
                    reward += weights["stationary_penalty"]

        reward += weights.get("step_penalty", 0.0)

        totalCells = self.gridSize * self.gridSize
        minReward = weights["new_cell_reward"]
        maxReward = weights["new_cell_reward_max"]
        vcp = weights["visited_cell_penalty"]
        for idx, robot in enumerate(self._robots):
            r, c = robot.row, robot.col
            if self._visited[r, c] == 0:
                cellsBefore = int(np.count_nonzero(self._visited > 0))
                scale = minReward + (maxReward - minReward) * cellsBefore / max(1, totalCells - 1)
                reward += scale
            elif vcp != 0.0 and idx in moved:
                reward += vcp
            self._visited[r, c] = 1

        self._stepCount += 1
        covered = self.coverage()

        if weights["frontier_shaping"] != 0.0:
            costAfter = self._global_assignment_cost()
            gammaS = float(weights.get("shaping_gamma", 0.99))

            endgameMultiplier = 1.0 + 3.0 * max(0.0, covered - 0.80) / 0.20
            reward += weights["frontier_shaping"] * endgameMultiplier * (costBefore - gammaS * costAfter)

        fullCoverage = covered >= 1.0
        terminated = fullCoverage
        truncated = (self._stepCount >= self.maxSteps) and not fullCoverage
        if fullCoverage:
            reward += weights["full_coverage_bonus"]
            if weights["efficiency_bonus"] != 0.0:
                stepsRemaining = max(0, self.maxSteps - self._stepCount)
                reward += weights["efficiency_bonus"] * stepsRemaining / self.maxSteps

        obs = self._collect_obs()
        self._lastAscii = self._ascii_render()
        info = {"coverage": covered, "ascii": self._lastAscii}
        self._trajectory.append(self._snapshot_step(actions=list(actionArray), reward=float(reward)))
        return obs, float(reward), terminated, truncated, info

    def coverage(self) -> float:
        return float(np.count_nonzero(self._visited > 0)) / (self.gridSize * self.gridSize)


    def _mr(self, r: int) -> int:
        return self.gridSize - 1 - r

    def setWallRemovalExtra(self, n: int) -> None:
        self._wallRemovalExtra = max(0, int(n))

    def _snapshot_maze_walls(self) -> list:

        walls = []
        for r in range(self.gridSize):
            rowWalls = []
            for c in range(self.gridSize):
                cell = self._maze.grid[r][c]
                rowWalls.append(dict(cell.walls))
            walls.append(rowWalls)
        return walls

    def _snapshot_step(self, actions, reward: float) -> dict:

        return {
            "robot_states": [(r.row, r.col, r.heading) for r in self._robots],
            "visited": self._visited.copy(),
            "actions": actions,
            "reward": reward,
            "coverage": self.coverage(),
        }

    def getEpisodeData(self) -> dict:

        return {
            "grid_size": self.gridSize,
            "num_robots": self.numRobots,
            "walls": self._mazeWallsSnapshot,
            "steps": list(self._trajectory),
        }

    def _spawn_robots(self) -> List[SimRobot]:

        corners = [
            SimRobot(n, 0, 1),
            SimRobot(0, 0, 1),
            SimRobot(0, n, 2),
            SimRobot(n, n, 0),
        ]
        robots: List[SimRobot] = list(corners[: min(self.numRobots, len(corners))])
        if self.numRobots > len(corners):
            placements = {(r.row, r.col) for r in robots}
            attempts = 0
            while len(robots) < self.numRobots and attempts < 1000:
                attempts += 1
                rr = self._rng.randrange(self.gridSize)
                cc = self._rng.randrange(self.gridSize)
                if (rr, cc) in placements:
                    continue
                placements.add((rr, cc))
                robots.append(SimRobot(rr, cc, self._rng.randrange(4)))
        if len(robots) < self.numRobots:
            raise RuntimeError("Failed to place all robots without overlap")
        return robots

    def _collect_obs(self) -> dict:

        return {
            "obs": self._fused_tensor(),
            "action_mask": self._compute_action_mask(),
        }

    def _resolve_joint_action(
        self,
        pendingMoves: Dict[int, Tuple[int, int]],
        currentPositions: List[Tuple[int, int]],
    ) -> Dict:

        robotTargets: Dict[int, Tuple[int, int]] = {}
        wallBlocked: set = set()

        for idx, target in pendingMoves.items():
            robot = self._robots[idx]
            if not self._in_bounds(*target) or self._has_wall(robot.row, robot.col, robot.heading):
                wallBlocked.add(idx)
            else:
                robotTargets[idx] = target

        robotBlocked: set = set()

        targetCount = Counter(robotTargets.values())
        contested = {idx for idx, tgt in robotTargets.items() if targetCount[tgt] > 1}
        for idx in contested:
            del robotTargets[idx]
            robotBlocked.add(idx)

        posToRobot: Dict[Tuple[int, int], int] = {pos: i for i, pos in enumerate(currentPositions)}
        swapFailed: set = set()
        for idx, tgt in list(robotTargets.items()):
            if idx in swapFailed:
                continue
            other = posToRobot.get(tgt)
            if (other is not None and other in robotTargets
                    and robotTargets[other] == currentPositions[idx]):
                swapFailed.add(idx)
                swapFailed.add(other)
        for idx in swapFailed:
            del robotTargets[idx]
            robotBlocked.add(idx)

        while True:
            moving = set(robotTargets.keys())
            stationaryCells = {currentPositions[i] for i in range(self.numRobots)
                                 if i not in moving}
            newlyBlocked = {idx for idx, tgt in robotTargets.items()
                             if tgt in stationaryCells}
            if not newlyBlocked:
                break
            for idx in newlyBlocked:
                del robotTargets[idx]
                robotBlocked.add(idx)

        return {"approved": robotTargets, "wall_blocked": wallBlocked, "robot_blocked": robotBlocked}

    def _compute_action_mask(self) -> np.ndarray:

        mask = np.ones(self._numJointActions, dtype=np.float32)
        n = len(self.ACTIONS)
        DIR_DELTA = [(-1, 0), (0, 1), (1, 0), (0, -1)]
        currentPositions = [(r.row, r.col) for r in self._robots]

        for joint in range(self._numJointActions):
            individualActions = [(joint // (n ** i)) % n for i in range(self.numRobots)]

            pending: Dict[int, Tuple[int, int]] = {}
            invalid = False
            for i, act in enumerate(individualActions):
                if act != 1:
                    continue
                robot = self._robots[i]
                dr, dc = DIR_DELTA[robot.heading]
                tgt = (robot.row + dr, robot.col + dc)
                pending[i] = tgt

            if invalid:
                mask[joint] = 0.0
                continue

            if not pending:
                continue

            res = self._resolve_joint_action(pending, currentPositions)
            if res["wall_blocked"] or res["robot_blocked"]:
                mask[joint] = 0.0

        return mask

    def _fused_tensor(self) -> np.ndarray:
 
        n_ch = 6 + self.numRobots
        tensor = np.zeros((self.gridSize, self.gridSize, n_ch), dtype=np.float32)
        for user_r in range(self.gridSize):
            mat_r = self._mr(user_r)
            for c in range(self.gridSize):
                visited = self._visited[mat_r, c] > 0
                tensor[user_r, c, 0] = 1.0 if visited else 0.0
                if visited:
                    cell = self._maze.grid[mat_r][c]
                    tensor[user_r, c, 1] = 1.0 if cell.walls["N"] else 0.0
                    tensor[user_r, c, 2] = 1.0 if cell.walls["E"] else 0.0
                    tensor[user_r, c, 3] = 1.0 if cell.walls["S"] else 0.0
                    tensor[user_r, c, 4] = 1.0 if cell.walls["W"] else 0.0
        for idx, robot in enumerate(self._robots):
            user_r = self._mr(robot.row)
            tensor[user_r, robot.col, 5 + idx] = (robot.heading + 1) / 4.0
        tensor[:, :, 5 + self.numRobots] = (self.maxSteps - self._stepCount) / self.maxSteps
        return tensor

    def _bfs_oriented_distances(self, startRow: int, startCol: int, startHeading: int) -> dict:

        DIR_DELTA = [(-1, 0), (0, 1), (1, 0), (0, -1)]
        distState: dict = {(startRow, startCol, startHeading): 0}
        distCell: dict = {(startRow, startCol): 0}
        queue: deque = deque([(startRow, startCol, startHeading)])
        while queue:
            r, c, h = queue.popleft()
            d = distState[(r, c, h)]
            # Forward
            if not self._has_wall(r, c, h):
                dr, dc = DIR_DELTA[h]
                nr, nc = r + dr, c + dc
                if self._in_bounds(nr, nc):
                    ns = (nr, nc, h)
                    if ns not in distState:
                        distState[ns] = d + 1
                        if (nr, nc) not in distCell:
                            distCell[(nr, nc)] = d + 1
                        queue.append(ns)
            for nh in ((h + 3) % 4, (h + 1) % 4):
                ns = (r, c, nh)
                if ns not in distState:
                    distState[ns] = d + 1
                    queue.append(ns)
        return distCell

    def _global_assignment_cost(self) -> float:

        frontier = [
            (r, c) for r in range(self.gridSize) for c in range(self.gridSize)
            if self._visited[r, c] == 0
        ]
        if not frontier:
            return 0.0
        large = float(self.gridSize * self.gridSize)
        nRobots = self.numRobots
        nFrontiers = len(frontier)
        cost = np.full((nRobots, nFrontiers), large, dtype=np.float32)
        for i, robot in enumerate(self._robots):
            dists = self._bfs_oriented_distances(robot.row, robot.col, robot.heading)
            for j, fc in enumerate(frontier):
                cost[i, j] = float(dists.get(fc, large))
        if nFrontiers >= nRobots:
            try:
                from scipy.optimize import linear_sum_assignment
                rowInd, colInd = linear_sum_assignment(cost)
                return float(cost[rowInd, colInd].sum())
            except ImportError:
                pass
        return float(cost.min(axis=1).sum())

    def _forward_target(self, robot: SimRobot) -> Tuple[int, int]:

        if robot.heading == 0:
            return robot.row - 1, robot.col
        if robot.heading == 1:
            return robot.row, robot.col + 1
        if robot.heading == 2:
            return robot.row + 1, robot.col
        return robot.row, robot.col - 1

    def _has_wall(self, row: int, col: int, heading: int) -> bool:
        cell = self._maze.grid[row][col]
        return cell.walls[{0: "N", 1: "E", 2: "S", 3: "W"}[heading]]

    def _in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.gridSize and 0 <= col < self.gridSize

    def _ascii_render(self) -> str:

        maze_lines = self._maze.asciiMap().splitlines()
        annotated = [list(line) for line in maze_lines]
        for idx, robot in enumerate(self._robots):
            row = 1 + robot.row * 2
            col = 2 + robot.col * 4
            label = str(idx + 1)
            if 0 <= row < len(annotated) and 0 <= col < len(annotated[row]):
                annotated[row][col] = label
        return "\n".join("".join(line) for line in annotated)

    def render(self):
        """Print the most recent ASCII maze to stdout."""
        print(self._last_ascii)


def envCreator(config: Dict) -> MultiRobotMazeEnv:
    return MultiRobotMazeEnv(**config)
