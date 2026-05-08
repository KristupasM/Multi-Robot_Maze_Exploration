from __future__ import annotations
import os
import sys
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple
sys.path.append(os.path.dirname(__file__))
from controller import Robot
from algorithms.dfs import DfsPlanner
from algorithms.frontier import FrontierPlanner
from algorithms.tremaux import TremauxPlanner
from mapping.config import loadControllerConfig
from mapping.mazeMap import dirs, n, e, s, w, MazeMap
from comms import MessageBus
from metric import RunMetrics
from utils import parseArgs

try:
    from .protocol import MotionAction, MessageType
except ImportError:  # pragma: no cover
    from protocol import MotionAction, MessageType  # type: ignore


DEFAULT_CELL_M = 0.25
DEFAULT_FRONT_SENSOR_OFFSET_M = 0.055
DEFAULT_SIDE_SENSOR_OFFSET_M = 0.028
CellCoord = Tuple[int, int]


class PlannerEventBus:

    def __init__(self):
        self._handlers: Dict[str, List] = {}

    def register(self, eventName: str, handler):

        if handler is None:
            return
        self._handlers.setdefault(eventName, []).append(handler)

    def emit(self, eventName: str, **payload):

        handlers = list(self._handlers.get(eventName, ()))
        for handler in handlers:
            try:
                handler(eventName, dict(payload))
            except Exception as e:
                print(f"[WARN] Event handler for '{eventName}' raised: {e}")

    def clear(self):
        self._handlers.clear()



class PlannerCoordinationLedger:

    def __init__(self, timeFn, defaultTtl: float):
        self.timeFn = timeFn
        self.defaultTtl = defaultTtl
        self._reservations: Dict[str, Dict] = {}
        self._next = 1

    def _now(self) -> float:
        return float(self.timeFn())

    def _normalize(self, cells: Iterable[Sequence[int]]) -> List[CellCoord]:
        out: List[CellCoord] = []
        seen = set()
        for cell in cells or ():
            if cell is None:
                continue
            rr, cc = int(cell[0]), int(cell[1])
            key = (rr, cc)
            if key in seen:
                continue
            seen.add(key)
            out.append(key)
        return out

    def _prune(self):
        now = self._now()
        expired = [k for k, v in self._reservations.items() if v["expires"] <= now]
        for k in expired:
            del self._reservations[k]

    def reserve(self, owner: str, cells, intent: Optional[str] = None, ttl: Optional[float] = None):

        norm = self._normalize(cells)
        if not norm:
            return None
        self._prune()
        token = intent or f"resv-{self._next}"
        if token in self._reservations:
            token = f"resv-{owner}-{self._next}"
        self._next += 1
        expires = self._now() + (ttl if ttl is not None else self.defaultTtl)
        self._reservations[token] = {
            "owner": owner,
            "cells": norm,
            "expires": expires,
        }
        return token

    def release(self, token: Optional[str]):
        if token is None:
            return
        self._reservations.pop(token, None)

    def renew(self, token: str, ttl: Optional[float] = None):

        self._prune()
        entry = self._reservations.get(token)
        if entry is None:
            return None
        entry["expires"] = self._now() + (ttl if ttl is not None else self.defaultTtl)
        return self.describe(token)

    def describe(self, token: Optional[str]):

        self._prune()
        if token is None:
            return None
        entry = self._reservations.get(token)
        if entry is None:
            return None
        return {
            "id": token,
            "owner": entry["owner"],
            "cells": [[r, c] for (r, c) in entry["cells"]],
            "expires": entry.get("expires", self._now()),
        }

    def conflicts(self, cells: Sequence[Sequence[int]]):

        norm = set(self._normalize(cells))
        out = []
        if not norm:
            return out
        self._prune()
        for token, entry in self._reservations.items():
            if norm.intersection(entry["cells"]):
                out.append({"id": token, "owner": entry["owner"], "cells": list(entry["cells"])})
        return out

    def snapshot(self):
        self._prune()
        snap = {}
        for token, entry in self._reservations.items():
            snap[token] = {
                "owner": entry["owner"],
                "cells": [[r, c] for (r, c) in entry["cells"]],
                "expires": entry.get("expires", self._now()),
            }
        return snap


class FrontierClaimRegistry:


    def __init__(self, timeFn, ttlS: float):
        self.timeFn = timeFn
        self.ttlS = ttlS
        self._claims: Dict[CellCoord, Dict] = {}

    def _now(self) -> float:
        return float(self.timeFn())

    def _prune(self):
        now = self._now()
        expired = [cell for cell, meta in self._claims.items() if meta.get("expires", now) <= now]
        for cell in expired:
            self._claims.pop(cell, None)

    def claim(self, owner: str, cell: CellCoord):

        cell = (int(cell[0]), int(cell[1]))
        expiry = self._now() + self.ttlS
        self._claims[cell] = {"owner": owner, "expires": expiry}
        return expiry

    def release(self, owner: str, cell: CellCoord):

        cell = (int(cell[0]), int(cell[1]))
        entry = self._claims.get(cell)
        if entry and entry.get("owner") == owner:
            self._claims.pop(cell, None)

    def releaseAny(self, cell: CellCoord):
        cell = (int(cell[0]), int(cell[1]))
        self._claims.pop(cell, None)

    def isClaimed(self, cell: CellCoord, requester: str) -> bool:

        self._prune()
        entry = self._claims.get((int(cell[0]), int(cell[1])))
        if entry is None:
            return False
        return entry.get("owner") != requester

    def snapshot(self):
        self._prune()
        return {cell: dict(meta) for cell, meta in self._claims.items()}




@dataclass
class RobotState:
    robotId: str
    cell: CellCoord
    heading: int
    busy: bool = False
    pendingCommand: Optional[str] = None
    pendingAction: Optional[str] = None
    lastContact: float = 0.0
    motionState: str = "IDLE"
    queueLen: int = 0
    pendingCells: List[CellCoord] = field(default_factory=list)


@dataclass
class RobotSession:
    state: RobotState
    api: "CentralRobotAPI"
    planner: object
    plannerName: str


class CentralRobotAPI:

    def __init__(self, controller: "CentralController", robotId: str):
        self.controller = controller
        self._robotId = robotId

    def pose(self):
        state = self.controller.states[self._robotId]
        return state.cell[0], state.cell[1], state.heading

    def time(self):
        return self.controller.simTime()

    def cell(self):
        state = self.controller.states[self._robotId]
        return state.cell

    def isBusy(self):
        state = self.controller.states[self._robotId]
        return state.busy or state.pendingCommand is not None

    def gridN(self):
        return self.controller.gridN

    def dirs(self):
        return dirs

    def inBounds(self, rr: int, cc: int):
        return self.controller.mazeMap.inBounds(rr, cc)

    def neighbor(self, rr: int, cc: int, d: int):
        return self.controller.mazeMap.neighbor(rr, cc, d)

    def wall(self, rr: int, cc: int, d: int):
        return self.controller.mazeMap.cell(rr, cc).walls[d]

    def visited(self, rr: int, cc: int):
        return self.controller.mazeMap.cell(rr, cc).visited

    def robotId(self):
        return self._robotId

    def claimFrontier(self, cell: CellCoord):
        return self.controller.claimFrontier(self._robotId, cell)

    def releaseFrontier(self, cell: CellCoord):
        self.controller.releaseFrontier(self._robotId, cell)

    def isFrontierClaimed(self, cell: CellCoord):
        return self.controller.isFrontierClaimed(self._robotId, cell)

    def frontierClaims(self):
        return self.controller.frontierClaims.snapshot()

    def eventBus(self):
        return self.controller.eventBus

    def onEvent(self, eventName: str, handler):
        self.controller.eventBus.register(eventName, handler)

    def emitEvent(self, eventName: str, **payload):
        self.controller.eventBus.emit(eventName, **payload)

    def reservePath(self, cells: Sequence[CellCoord], intent: Optional[str] = None, ttl: Optional[float] = None):
        return self.controller.reserveCells(self._robotId, cells, intent=intent, ttl=ttl)

    def releaseReservation(self, token: Optional[str], reason: str = "done"):
        self.controller.releaseReservation(token)

    def reservationTtl(self, steps: int = 1):
        base = self.controller.controllerCfg.coordination.reservationTtlS
        return base * max(1, int(steps))

    def reservationConflicts(self, cells: Sequence[CellCoord]):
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
        return self.controller.requestDrive(self._robotId, cells=1)


def createPlanner(algo: str, api: CentralRobotAPI):

    normalized = str(algo or "dfs").strip().lower()
    if normalized == "frontier" or normalized == "frontier_explore":
        return FrontierPlanner(api), "FRONTIER"
    if normalized == "tremaux":
        return TremauxPlanner(api), "TREMAUX"
    if normalized == "mappo":
        try:
            from .algorithms.ppo import MAPPOPlanner
        except ImportError:
            from algorithms.ppo import MAPPOPlanner
        return MAPPOPlanner(api), "MAPPO"
    return DfsPlanner(api), "DFS"


class CentralController:

    def __init__(self, args: Dict[str, str]):
        self.robot = Robot()
        self.args = args
        self.timeStep = int(self.robot.getBasicTimeStep())
        self.controllerCfg = loadControllerConfig(
            configPath=args.get("config") or os.path.join(os.path.dirname(__file__), "config", "controllerDefaults.json"),
            gridOverride=args.get("grid"),
        )
        motionCfg = self.controllerCfg.motion
        self.cellSizeM = float(getattr(motionCfg, "cellSizeM", DEFAULT_CELL_M))
        self.frontSensorOffsetM = float(getattr(motionCfg, "frontSensorOffsetM", DEFAULT_FRONT_SENSOR_OFFSET_M))
        self.sideSensorOffsetM = float(getattr(motionCfg, "sideSensorOffsetM", DEFAULT_SIDE_SENSOR_OFFSET_M))
        self.gridN = self.controllerCfg.gridSize
        halfCell = self.cellSizeM * 0.5
        expectedFront = max(0.0, halfCell - self.frontSensorOffsetM)
        expectedSide = max(0.0, halfCell - self.sideSensorOffsetM)
        frontThresh = expectedFront + self.controllerCfg.frontWallMarginM
        sideThresh = expectedSide + self.controllerCfg.sideWallMarginM
        self.mapCfg = self.controllerCfg.toMapConfig(frontThresh, sideThresh)
        self.mazeMap = MazeMap(self.mapCfg)
        self.eventBus = PlannerEventBus()
        self.ledger = PlannerCoordinationLedger(self.simTime, self.controllerCfg.coordination.reservationTtlS)
        self.frontierClaims = FrontierClaimRegistry(self.simTime, self.controllerCfg.coordination.frontierClaimTtlS)
        self.messageBus = MessageBus(
            self.robot,
            self.timeStep,
            emitterName=args.get("tx", "radioEmitter"),
            receiverName=args.get("rx", "radioReceiver"),
        )
        self.states: Dict[str, RobotState] = {}
        self.sessions: Dict[str, RobotSession] = {}
        self.displayHosts: Set[str] = set()
        self.lastBeams: Dict[str, Tuple[Optional[float], Optional[float], Optional[float]]] = {}
        self.coverageComplete = False
        self.algo = args.get("algo", self.controllerCfg.planner.defaultAlgo)
        self._commandCounter = 0
        self.shutdownRequested = False
        self.shutdownComplete = False
        self.metricsDir = os.path.join(os.path.dirname(__file__), "metrics")
        self.metrics = RunMetrics(
            self.mazeMap.totalCells(),
            self.cellSizeM,
            {
                "algo": self.algo,
                "grid": str(self.gridN),
            },
        )
        self.metrics.startRun(self.simTime())

    def simTime(self) -> float:
        try:
            return self.robot.getTime()
        except Exception:
            return 0.0

    def log(self, level: str, robotId: str, msg: str):
        print(f"[{self.simTime():.2f}] {level} {robotId}: {msg}")

    def ensureSession(self, robotId: str, cell: CellCoord, heading: int):

        if robotId in self.sessions:
            state = self.states[robotId]
            state.cell = cell
            state.heading = heading
            return self.sessions[robotId]
        state = RobotState(robotId=robotId, cell=cell, heading=heading)
        self.states[robotId] = state
        api = CentralRobotAPI(self, robotId)
        planner, plannerName = createPlanner(self.algo, api)
        session = RobotSession(state=state, api=api, planner=planner, plannerName=plannerName)
        self.sessions[robotId] = session
        self.log("INFO", robotId, f"Planner {plannerName} ready")
        self.metrics.ensureRobot(robotId)
        return session

    def run(self):
        while self.robot.step(self.timeStep) != -1:
            if self.messageBus is not None:
                self.messageBus.poll(self._handlePacket)
            self._dispatchPlanners()
            if not self.coverageComplete and self.mazeMap.allCellsVisited():
                self._beginCoverageShutdown()
            if self.shutdownRequested and not self.shutdownComplete and self._allRobotsIdle():
                self._finalizeShutdown()
                break

        if not self.shutdownComplete:
            self._finalizeShutdown()

    def _handlePacket(self, packet: Dict):
        mtype = packet.get("type")
        robotId = packet.get("robot_id")
        if not robotId:
            return
        if mtype == MessageType.robotHello:
            cell = tuple(packet.get("cell", (0, 0)))
            heading = int(packet.get("heading", 0)) % 4
            self.ensureSession(robotId, (int(cell[0]), int(cell[1])), heading)
            if packet.get("display_host"):
                self.displayHosts.add(robotId)
        elif mtype == MessageType.status:
            self._handleStatus(robotId, packet)
        elif mtype == MessageType.motionComplete:
            self._handleMotionComplete(robotId, packet)
        elif mtype == MessageType.cellObservation:
            self._handleCellObservation(robotId, packet)

    def _handleStatus(self, robotId: str, packet: Dict):
        cell = packet.get("cell")
        heading = packet.get("heading")
        cellTuple = (int(cell[0]), int(cell[1])) if cell else (0, 0)
        session = self.ensureSession(robotId, cellTuple, int(heading or 0))
        session.state.motionState = packet.get("motion_state", session.state.motionState)
        session.state.queueLen = int(packet.get("queue_len", session.state.queueLen))
        session.state.lastContact = self.simTime()
        self._broadcastRobotTracking()

    def _handleMotionComplete(self, robotId: str, packet: Dict):
        session = self.sessions.get(robotId)
        if not session:
            return
        state = session.state
        prevCell = state.cell
        completedAction = state.pendingAction
        state.busy = False
        state.pendingCommand = None
        state.pendingAction = None
        state.pendingCells = []
        cell = packet.get("cell")
        heading = packet.get("heading")
        if cell:
            state.cell = (int(cell[0]), int(cell[1]))
        if heading is not None:
            state.heading = int(heading) % 4
        newCell = state.cell
        steps = abs(newCell[0] - prevCell[0]) + abs(newCell[1] - prevCell[1])
        if steps > 0:
            self.metrics.recordDistance(robotId, steps)
        success = bool(packet.get("success", True))
        if completedAction in (MotionAction.drive, MotionAction.turn):
            self.metrics.recordStep(robotId, completedAction, success)

    def _handleCellObservation(self, robotId: str, packet: Dict):
        cellRaw = packet.get("cell")
        heading = int(packet.get("heading", 0)) % 4
        if cellRaw is None:
            return
        rr, cc = int(cellRaw[0]), int(cellRaw[1])
        cellObj = self.mazeMap.cell(rr, cc)
        wasVisited = bool(cellObj.visited)
        self.mazeMap.markEntered(rr, cc)
        self.metrics.recordVisit(robotId, isNew=not wasVisited, timestamp=self.simTime())
        walls = packet.get("walls", [])
        if isinstance(walls, list) and len(walls) == 3:
            self.mazeMap.applyObservation(rr, cc, heading, tuple(walls))
        beams = packet.get("beams")
        if isinstance(beams, list) and len(beams) == 3:
            self.lastBeams[robotId] = tuple(beams)
        self.eventBus.emit("walls_committed", cell=(rr, cc), heading=heading, walls=walls)
        self._broadcastMapSnapshot()

    def _dispatchPlanners(self):
        if self.shutdownRequested:
            return
        for session in self.sessions.values():
            if session.planner is None:
                continue
            if session.state.busy or session.state.pendingCommand is not None:
                continue
            try:
                session.planner.step()
            except Exception as exc:
                self.log("ERROR", session.state.robotId, f"Planner error {exc}")

    def _nextCommandId(self) -> str:
        self._commandCounter += 1
        return f"cmd-{self._commandCounter}"

    def requestTurn(self, robotId: str, targetHeading: int):

        state = self.states.get(robotId)
        if state is None:
            return
        if state.busy or state.pendingCommand:
            return
        if targetHeading % 4 == state.heading % 4:
            return
        commandId = self._nextCommandId()
        payload = {
            "type": MessageType.motionCommand,
            "robot_id": robotId,
            "command_id": commandId,
            "action": MotionAction.turn,
            "target_heading": int(targetHeading % 4),
        }
        self.messageBus.broadcast(payload)
        state.busy = True
        state.pendingCommand = commandId
        state.pendingAction = MotionAction.turn
        state.pendingCells = []

    def requestDrive(self, robotId: str, cells: int = 1):

        state = self.states.get(robotId)
        if state is None:
            return False
        if state.busy or state.pendingCommand:
            return False
        pathCells = self._projectDrivePath(state, cells)
        if not pathCells:
            self.log("DEBUG", robotId, "Drive rejected: invalid path projection")
            return False
        blocker = self._blockingRobot(pathCells, robotId)
        if blocker is not None:
            self.metrics.recordSafetyEvent(robotId, "deferred")
            self.log("DEBUG", robotId, f"Drive deferred: robot {blocker} occupies {pathCells[0]}")
            return False
        conflicts = self.reservationConflicts(pathCells)
        if conflicts:
            self.metrics.recordSafetyEvent(robotId, "deferred")
            conflictIds = ",".join(sorted({entry.get("owner", "?") for entry in conflicts}))
            self.log("DEBUG", robotId, f"Drive deferred: reservation conflict with {conflictIds}")
            return False
        commandId = self._nextCommandId()
        payload = {
            "type": MessageType.motionCommand,
            "robot_id": robotId,
            "command_id": commandId,
            "action": MotionAction.drive,
            "cells": int(cells),
        }
        self.messageBus.broadcast(payload)
        state.busy = True
        state.pendingCommand = commandId
        state.pendingAction = MotionAction.drive
        state.pendingCells = list(pathCells)
        return True

    def sendStop(self, robotId: str):
        state = self.states.get(robotId)
        if state is None:
            return
        commandId = self._nextCommandId()
        payload = {
            "type": MessageType.motionCommand,
            "robot_id": robotId,
            "command_id": commandId,
            "action": MotionAction.stop,
        }
        self.messageBus.broadcast(payload)
        state.busy = True
        state.pendingCommand = commandId
        state.pendingAction = MotionAction.stop
        state.pendingCells = []

    def reserveCells(self, owner: str, cells: Sequence[CellCoord], intent: Optional[str] = None, ttl: Optional[float] = None):
        return self.ledger.reserve(owner, cells, intent=intent, ttl=ttl)

    def releaseReservation(self, token: Optional[str]):
        self.ledger.release(token)

    def reservationConflicts(self, cells: Sequence[CellCoord]):
        return self.ledger.conflicts(cells)

    def claimFrontier(self, owner: str, cell: CellCoord):
        return self.frontierClaims.claim(owner, cell)

    def releaseFrontier(self, owner: str, cell: CellCoord):
        self.frontierClaims.release(owner, cell)

    def _mapCellsPayload(self):
        cells = []
        for rr in range(self.gridN):
            row = []
            for cc in range(self.gridN):
                cell = self.mazeMap.cell(rr, cc)
                row.append({
                    "walls": list(cell.walls),
                    "visited": bool(cell.visited),
                    "visits": int(cell.visits),
                })
            cells.append(row)
        return cells

    def _broadcastMapSnapshot(self):
        if not self.displayHosts:
            return
        cellsPayload = self._mapCellsPayload()
        robotsPayload = [
            {
                "id": robotId,
                "cell": [state.cell[0], state.cell[1]],
                "heading": state.heading,
                "beams": list(self.lastBeams.get(robotId, (None, None, None))),
            }
            for robotId, state in self.states.items()
        ]
        for host in list(self.displayHosts):
            packet = {
                "type": MessageType.mapSnapshot,
                "robot_id": host,
                "grid": self.gridN,
                "cells": cellsPayload,
                "robots": robotsPayload,
                "time": self.simTime(),
            }
            self.messageBus.broadcast(packet)

    def _broadcastRobotTracking(self):
        if not self.displayHosts:
            return
        robotsPayload = [
            {
                "id": robotId,
                "cell": [state.cell[0], state.cell[1]],
                "heading": state.heading,
                "beams": list(self.lastBeams.get(robotId, (None, None, None))),
            }
            for robotId, state in self.states.items()
        ]
        packetTime = self.simTime()
        for host in list(self.displayHosts):
            packet = {
                "type": MessageType.robotTracking,
                "robot_id": host,
                "robots": robotsPayload,
                "grid": self.gridN,
                "time": packetTime,
            }
            self.messageBus.broadcast(packet)

    def isFrontierClaimed(self, requester: str, cell: CellCoord):
        return self.frontierClaims.isClaimed(cell, requester)

    def remoteRobotCells(self, exclude: Optional[str] = None):
        out = []
        for robotId, state in self.states.items():
            if robotId == exclude:
                continue
            out.append(state.cell)
        return out

    def _beginCoverageShutdown(self):
        if self.shutdownRequested:
            return
        self.coverageComplete = True
        self.shutdownRequested = True
        self.eventBus.emit("coverage_complete", reason="global")
        self.log("INFO", "controller", "Coverage complete, awaiting robots to finish current motion")

    def _allRobotsIdle(self) -> bool:
        for state in self.states.values():
            if state.busy or state.pendingCommand is not None:
                return False
        return True

    def _finalizeShutdown(self):
        if self.shutdownComplete:
            return
        self.shutdownComplete = True
        reason = "coverage complete" if self.coverageComplete else "simulation ended (partial run)"
        self.log("INFO", "controller", f"Finalizing run: {reason}")
        self.metrics.writeReports(self.metricsDir, self.simTime())

    def _projectDrivePath(self, state: RobotState, cells: int) -> List[CellCoord]:

        if cells <= 0:
            return []
        rr, cc = state.cell
        heading = state.heading % 4
        path: List[CellCoord] = []
        for _ in range(int(cells)):
            nr, nc = self.mazeMap.neighbor(rr, cc, heading)
            if not self.mazeMap.inBounds(nr, nc):
                return []
            path.append((nr, nc))
            rr, cc = nr, nc
        return path

    def _blockingRobot(self, pathCells: Sequence[CellCoord], requester: str) -> Optional[str]:

        occupied = {}
        for robotId, otherState in self.states.items():
            if robotId == requester:
                continue
            occupied[tuple(otherState.cell)] = robotId
            for pending in otherState.pendingCells:
                key = tuple(pending)
                occupied.setdefault(key, robotId)
        for cell in pathCells:
            robotId = occupied.get(tuple(cell))
            if robotId is not None:
                return robotId
        return None


def runCentralController(args: Dict[str, str]):

    controller = CentralController(args)
    controller.run()
