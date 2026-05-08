from __future__ import annotations
import math
import os
import sys
import uuid
from collections import deque
from typing import Deque, Dict, List, Optional, Sequence, Set, Tuple
sys.path.append(os.path.dirname(__file__))
from controller import Robot
from mapping.config import loadControllerConfig
from mapping.mazeMap import dirs, n, e, s, w
from comms import MessageBus
from utils import parseArgs

try:
    from .protocol import (
        MotionAction,
        MessageType,
        buildCellObservation,
        buildMotionComplete,
        buildStatus,
        packetTargetsRobot,
    )
except ImportError:
    from protocol import (
        MotionAction,
        MessageType,
        buildCellObservation,
        buildMotionComplete,
        buildStatus,
        packetTargetsRobot,
    )


DEFAULT_CELL_M = 0.25
DEFAULT_WHEEL_RADIUS_M = 0.03375
DEFAULT_FRONT_SENSOR_OFFSET_M = 0.055
DEFAULT_SIDE_SENSOR_OFFSET_M = 0.028

DIR_TO_ROW = {n: +1, e: 0, s: -1, w: 0}
DIR_TO_COL = {n: 0, e: +1, s: 0, w: -1}


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def normalizeAngleRad(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle <= -math.pi:
        angle += 2.0 * math.pi
    return angle


def angleDiffRad(target: float, current: float) -> float:
    return normalizeAngleRad(target - current)


def dsValueToMeters(sensor, value=None) -> float:

    reading = float(sensor.getValue() if value is None else value)
    lookupEntries: list = []
    try:
        lookupEntries = list(sensor.getLookupTable())
    except Exception:
        lookupEntries = []
    if len(lookupEntries) < 6:
        return reading
    pairs = [(float(lookupEntries[i]), float(lookupEntries[i + 1])) for i in range(0, len(lookupEntries), 3)]
    (distanceNear, valueNear) = pairs[0]
    (distanceFar, valueFar) = pairs[-1]
    if valueFar == valueNear:
        return distanceFar
    return distanceNear + (reading - valueNear) * (distanceFar - distanceNear) / (valueFar - valueNear)


def median(values: Sequence[float]) -> Optional[float]:

    filtered = [float(v) for v in values if v is not None]
    if not filtered:
        return None
    ordered = sorted(filtered)
    count = len(ordered)
    mid = count // 2
    if count % 2 == 1:
        return ordered[mid]
    return 0.5 * (ordered[mid - 1] + ordered[mid])


def parseRc(value: str, default: Tuple[int, int]) -> Tuple[int, int]:

    try:
        parts = value.split(",")
        return int(parts[0]), int(parts[1])
    except Exception:
        return default


def clampCell(rc: Tuple[int, int], gridN: int) -> Tuple[int, int]:

    return (max(0, min(gridN - 1, rc[0])), max(0, min(gridN - 1, rc[1])))




class SensorSuite:

    def __init__(self, frontSensor, leftSensor, rightSensor, filterLen: int = 7):
        self.frontSensor = frontSensor
        self.leftSensor = leftSensor
        self.rightSensor = rightSensor
        self.frontBuf: Deque[float] = deque(maxlen=filterLen)
        self.leftBuf: Deque[float] = deque(maxlen=filterLen)
        self.rightBuf: Deque[float] = deque(maxlen=filterLen)
        self._last: Tuple[Optional[float], Optional[float], Optional[float]] = (None, None, None)

    def update(self):

        self.frontBuf.append(dsValueToMeters(self.frontSensor))
        self.leftBuf.append(dsValueToMeters(self.leftSensor))
        self.rightBuf.append(dsValueToMeters(self.rightSensor))

    def beams(self) -> Tuple[Optional[float], Optional[float], Optional[float]]:

        beamF = median(self.frontBuf)
        beamL = median(self.leftBuf)
        beamR = median(self.rightBuf)
        if beamF is None or beamL is None or beamR is None:
            self._last = (
                dsValueToMeters(self.frontSensor),
                dsValueToMeters(self.leftSensor),
                dsValueToMeters(self.rightSensor),
            )
        else:
            self._last = (beamF, beamL, beamR)
        return self._last


class MotionController:

    IDLE, DRIVE, TURN, SETTLE = range(4)
    idle, drive, turn, settle = IDLE, DRIVE, TURN, SETTLE

    def __init__(self, agent: "RobotAgent"):

        self.agent = agent
        self.state = self.IDLE
        self.queue: Deque[Tuple[str, float]] = deque()
        self.completed: Optional[Tuple[str, object]] = None
        self.goalDist = 0.0
        self.l0 = 0.0
        self.r0 = 0.0
        self.yawRef = 0.0
        self.turnTargetYaw = 0.0
        self.turnTargetHeading = 0
        self._turnStable = 0
        self._settleSteps = 0
        self._settleToken: Optional[Tuple[str, object]] = None
        self._emStopCount = 0
        self.driveProgress = 0.0

    def isBusy(self) -> bool:

        return self.state != self.IDLE or bool(self.queue)

    def driveCells(self, cells: float):

        if cells <= 0:
            return
        distance = float(cells) * self.agent.cellSizeM
        self.queue.append((MotionAction.drive, distance))

    def turnRelative(self, degrees: float):

        if degrees == 0:
            return
        self.queue.append((MotionAction.turn, degrees))

    def update(self):

        if self.state == self.idle and self.queue:
            self._startNext()
        if self.state == self.drive:
            self._updateDrive()
        elif self.state == self.turn:
            self._updateTurn()
        elif self.state == self.settle:
            self._updateSettle()
        else:
            self.agent.setWheelSpeeds(0.0, 0.0)
            self.driveProgress = 0.0

    def _startNext(self):
        kind, value = self.queue.popleft()
        if kind == MotionAction.drive:
            self._startDrive(value)
        elif kind == MotionAction.turn:
            self._startTurn(value)

    def _startDrive(self, distanceM: float):
        self.state = self.DRIVE
        self.completed = None
        self._emStopCount = 0
        self.driveProgress = 0.0
        self.goalDist = distanceM
        self.l0 = self.agent.leftEnc.getValue()
        self.r0 = self.agent.rightEnc.getValue()
        self.yawRef = self.agent.desiredYawForHeading(self.agent.heading)

    def _startTurn(self, degrees: float):
        self.state = self.TURN
        self.completed = None
        steps = int(round(degrees / 90.0))
        self.turnTargetHeading = (self.agent.heading - steps) % 4
        self.turnTargetYaw = self.agent.desiredYawForHeading(self.turnTargetHeading)
        self._turnStable = 0

    def _startSettle(self, completion: Tuple[str, object]):
        self.state = self.SETTLE
        self._settleToken = completion
        self._settleSteps = max(1, int(0.2 / self.agent.dtSeconds))
        self.agent.setWheelSpeeds(0.0, 0.0)

    def _updateDrive(self):
        meters = self.agent.metersFromEncoders(self.l0, self.r0)
        if meters < 0:
            meters = 0.0
        self.driveProgress = meters
        remaining = self.goalDist - meters
        beamF = dsValueToMeters(self.agent.frontTof)
        if beamF <= self.agent.frontStopM and remaining > 0.02:
            self._emStopCount += 1
        else:
            self._emStopCount = 0
        if self._emStopCount >= self.agent.driveEmergencyStopCount:
            self._startSettle(("drive_blocked", {"progress": meters, "beam": beamF}))
            return
        if remaining <= self.agent.driveTolM:
            self._startSettle((MotionAction.drive, meters))
            return
        desiredW = self.agent.driveSpeedMs / self.agent.wheelRadiusM
        cruiseW = clamp(desiredW, 0.5, self.agent.maxWheelW * 0.35) * self.agent.forwardSign
        minW = 0.8 * self.agent.forwardSign
        rampDist = 0.14
        scale = clamp(remaining / rampDist, 0.0, 1.0)
        wBase = clamp(abs(cruiseW) * scale, abs(minW), abs(cruiseW)) * (1 if self.agent.forwardSign >= 0 else -1)
        err = angleDiffRad(self.yawRef, self.agent.getYawRad())
        delta = clamp(self.agent.headingKp * err, -abs(wBase) * 0.7, abs(wBase) * 0.7)
        self.agent.setWheelSpeeds(wBase - delta, wBase + delta)

    def _updateTurn(self):
        err = angleDiffRad(self.turnTargetYaw, self.agent.getYawRad())
        errDeg = abs(math.degrees(err))
        if errDeg <= self.agent.turnTolDeg:
            self._turnStable += 1
        else:
            self._turnStable = 0
        if self._turnStable >= self.agent.turnStableSteps:
            self._startSettle((MotionAction.turn, {"heading": self.turnTargetHeading}))
            return
        signNow = 1.0 if err > 0 else -1.0
        w = min(abs(err) * self.agent.turnKp, self.agent.turnMaxW)
        if errDeg < 15.0:
            w = min(w, 0.6)
        if errDeg < 5.0:
            w = min(w, 0.3)
        w *= self.agent.turnSign
        self.agent.setWheelSpeeds(-signNow * w, signNow * w)

    def _updateSettle(self):
        self.agent.setWheelSpeeds(0.0, 0.0)
        self._settleSteps -= 1
        if self._settleSteps <= 0:
            self.state = self.IDLE
            self.completed = self._settleToken
            self._settleToken = None
            self.driveProgress = 0.0

class RobotAgent:

    def __init__(self, args: Dict[str, str]):
        self.robot = Robot()
        self.args = args
        self.timeStep = int(self.robot.getBasicTimeStep())
        self.dtSeconds = self.timeStep / 1000.0
        self.robotId = self.robot.getName()
        cfgPath = args.get("config")
        gridOverride = args.get("grid")
        defaultCfg = os.path.join(os.path.dirname(__file__), "config", "controllerDefaults.json")
        self.controllerCfg = loadControllerConfig(
            configPath=cfgPath or defaultCfg,
            gridOverride=gridOverride,
        )
        motionCfg = self.controllerCfg.motion
        self.cellSizeM = float(getattr(motionCfg, "cellSizeM", DEFAULT_CELL_M))
        self.wheelRadiusM = float(getattr(motionCfg, "wheelRadiusM", DEFAULT_WHEEL_RADIUS_M))
        self.frontSensorOffsetM = float(getattr(motionCfg, "frontSensorOffsetM", DEFAULT_FRONT_SENSOR_OFFSET_M))
        self.sideSensorOffsetM = float(getattr(motionCfg, "sideSensorOffsetM", DEFAULT_SIDE_SENSOR_OFFSET_M))
        stopOverride = getattr(motionCfg, "frontStopDistanceM", None)
        self.gridN = self.controllerCfg.gridSize
        startRc = parseRc(args.get("start", "0,0"), (0, 0))
        self.cell = clampCell(startRc, self.gridN)
        self.heading = 0
        self.commandQueue: Deque[Dict] = deque()
        self.activeCommand: Optional[Dict] = None
        self.maxWheelW = 0.0
        self.lastStatus = 0.0
        self.statusInterval = float(args.get("status_interval", 0.25))
        self.displayDeviceName = args.get("display_device", "mapDisplay")
        self.displayHostEnabled = bool(args.get("display_host"))
        self.mapDisplay = None
        self._mapCellsCache: List[List[Dict]] = self._blankMapCells(self.gridN)
        self._mapGridSize = self.gridN
        self._robotTracks: List[Dict] = [
            {
                "id": self.robotId,
                "cell": [self.cell[0], self.cell[1]],
                "heading": self.heading,
                "beams": [None, None, None],
            }
        ]
        self.displayRefreshHz = float(args.get("display_refresh_hz", 12.0))
        self.displayRefreshInterval = 0.0 if self.displayRefreshHz <= 0 else 1.0 / self.displayRefreshHz
        self._lastDisplayRefresh = 0.0
        if self.displayHostEnabled:
            try:
                self.mapDisplay = self.robot.getDevice(self.displayDeviceName)
            except Exception:
                self.mapDisplay = None
        self.driveSpeedMs = motionCfg.driveSpeedMS
        self.headingKp = motionCfg.headingKp
        self.driveTolM = motionCfg.driveTolM
        self.turnKp = motionCfg.turnKp
        self.turnMaxW = motionCfg.turnMaxW
        self.turnTolDeg = motionCfg.turnTolDeg
        self.turnStableSteps = motionCfg.turnStableSteps
        self.forwardSign = motionCfg.forwardSign
        self.turnSign = motionCfg.turnSign
        self.driveEmergencyStopCount = 3
        self.frontStopM = float(stopOverride) if stopOverride is not None else max(0.02, self._expectedFrontClearance())
        self._initDevices()
        self.motion = MotionController(self)
        self.sensors = SensorSuite(self.frontTof, self.leftTof, self.rightTof)
        self.messageBus = MessageBus(
            self.robot,
            self.timeStep,
            emitterName=args.get("tx", "radioEmitter"),
            receiverName=args.get("rx", "radioReceiver"),
        )
        self._announceSelf()
        self._sampleAndBroadcastCell(initial=True)

    def _initDevices(self):
        self.leftMotor = self.robot.getDevice("leftMotor")
        self.rightMotor = self.robot.getDevice("rightMotor")
        self.leftMotor.setPosition(float("inf"))
        self.rightMotor.setPosition(float("inf"))
        self.leftMotor.setVelocity(0.0)
        self.rightMotor.setVelocity(0.0)
        self.leftEnc = self.robot.getDevice("leftEncoder")
        self.rightEnc = self.robot.getDevice("rightEncoder")
        self.frontTof = self.robot.getDevice("frontToF")
        self.leftTof = self.robot.getDevice("leftToF")
        self.rightTof = self.robot.getDevice("rightToF")
        self.imu = self.robot.getDevice("imu")
        for sensor in (self.leftEnc, self.rightEnc, self.frontTof, self.leftTof, self.rightTof, self.imu):
            if sensor is not None:
                sensor.enable(self.timeStep)
        try:
            self.leftMotor.setAcceleration(80.0)
            self.rightMotor.setAcceleration(80.0)
        except Exception as e:
            print(f"[WARN] setAcceleration() not supported on this motor: {e}")
        self.maxWheelW = min(self.leftMotor.getMaxVelocity(), self.rightMotor.getMaxVelocity())
        warmup = int(self.args.get("sensor_warmup_steps", "3"))
        for _ in range(max(0, warmup)):
            if self.robot.step(self.timeStep) == -1:
                break
        self.heading = self.snapHeadingFromYaw(self.getYawRad())

    def _announceSelf(self):
        hello = {
            "type": MessageType.robotHello,
            "robot_id": self.robotId,
            "cell": [self.cell[0], self.cell[1]],
            "heading": self.heading,
            "time": self.simTime(),
            "display_host": bool(self.mapDisplay),
        }
        self.messageBus.broadcast(hello)

    def simTime(self) -> float:
        try:
            return self.robot.getTime()
        except Exception:
            return 0.0

    def getYawRad(self) -> float:

        _, _, yaw = self.imu.getRollPitchYaw()
        return normalizeAngleRad(yaw)

    def desiredYawForHeading(self, heading: int) -> float:

        return normalizeAngleRad(-heading * (math.pi / 2.0))

    def snapHeadingFromYaw(self, yawRad: float) -> int:

        yawDeg = math.degrees(yawRad)
        snapped = (round(yawDeg / 90.0) * 90.0) % 360.0
        return int((-snapped / 90.0) % 4)

    def metersFromEncoders(self, l0: float, r0: float) -> float:

        dl = (self.leftEnc.getValue() - l0) * self.wheelRadiusM
        dr = (self.rightEnc.getValue() - r0) * self.wheelRadiusM
        return 0.5 * (dl + dr)

    def setWheelSpeeds(self, leftW: float, rightW: float):

        leftW = clamp(leftW, -self.maxWheelW, self.maxWheelW)
        rightW = clamp(rightW, -self.maxWheelW, self.maxWheelW)
        self.leftMotor.setVelocity(leftW)
        self.rightMotor.setVelocity(rightW)

    def run(self):
        while self.robot.step(self.timeStep) != -1:
            if self.messageBus is not None:
                self.messageBus.poll(self._handlePacket)
            self.sensors.update()
            self._updateLocalTrack()
            self.motion.update()
            self._processMotionCompletion()
            self._maybeStartCommand()
            self._maybeSendStatus()
            self._maybeRefreshDisplay()

    def _handlePacket(self, packet: Dict):

        if not packetTargetsRobot(packet, self.robotId):
            return
        if packet.get("type") == MessageType.motionCommand:
            self.commandQueue.append(packet)
        elif packet.get("type") == MessageType.mapSnapshot:
            self._renderMapSnapshot(packet)
        elif packet.get("type") == MessageType.robotTracking:
            self._handleRobotTracking(packet)

    def _maybeStartCommand(self):
        if self.activeCommand or self.motion.isBusy():
            return
        if not self.commandQueue:
            return
        self.activeCommand = self.commandQueue.popleft()
        self._startCommand(self.activeCommand)

    def _startCommand(self, command: Dict):

        action = command.get("action")
        if action == MotionAction.drive:
            cells = float(command.get("cells", 1))
            if cells <= 0:
                self._sendImmediateComplete(command, reason="invalid_drive")
                return
            self.motion.driveCells(cells)
        elif action == MotionAction.turn:
            targetHeading = command.get("target_heading")
            if targetHeading is not None:
                self._turnToHeading(int(targetHeading))
            else:
                degrees = float(command.get("degrees", 0))
                if degrees == 0:
                    self._sendImmediateComplete(command, reason="noop_turn")
                    return
                self.motion.turnRelative(degrees)
        elif action == MotionAction.stop:
            self.motion.queue.clear()
            self.motion.state = self.motion.idle
            self.setWheelSpeeds(0.0, 0.0)
            self._sendComplete(command, MotionAction.stop, success=True)
            self.activeCommand = None
        else:
            self._sendImmediateComplete(command, reason="unknown_action")
            self.activeCommand = None

    def _turnToHeading(self, target: int):

        target = int(target) % 4
        diff = (target - self.heading) % 4
        if diff == 0:
            self._sendImmediateComplete(self.activeCommand, reason="already_aligned")
            self.activeCommand = None
            return
        if diff == 1:
            self.motion.turnRelative(-90.0)
        elif diff == 3:
            self.motion.turnRelative(90.0)
        else:
            self.motion.turnRelative(180.0)

    def _processMotionCompletion(self):
        if not self.motion.completed:
            return
        kind, payload = self.motion.completed
        self.motion.completed = None
        if kind == MotionAction.turn:
            self.heading = self.snapHeadingFromYaw(self.getYawRad())
            self._sendComplete(self.activeCommand, MotionAction.turn, success=True)
            self.activeCommand = None
        elif kind == MotionAction.drive:
            self._advanceCell()
            self._sampleAndBroadcastCell()
            self._sendComplete(self.activeCommand, MotionAction.drive, success=True)
            self.activeCommand = None
        elif kind == "drive_blocked":
            self._maybeCreditCellEntry(payload)
            self._emitBlockedFrontWall()
            self._sendComplete(self.activeCommand, MotionAction.drive, success=False, details=payload)
            self.activeCommand = None

    def _advanceCell(self):
        dr = DIR_TO_ROW[self.heading]
        dc = DIR_TO_COL[self.heading]
        nr = clampCell((self.cell[0] + dr, self.cell[1] + dc), self.gridN)
        self.cell = nr

    def _sampleAndBroadcastCell(self, initial: bool = False):

        beams = self.sensors.beams()
        walls = self._classifyWalls(beams)
        message = buildCellObservation(
            self.robotId,
            self.cell,
            self.heading,
            walls,
            beams,
            self.simTime(),
        )
        message["initial"] = initial
        self.messageBus.broadcast(message)

    def _emitBlockedFrontWall(self):
        beams = self.sensors.beams()
        classified = list(self._classifyWalls(beams))
        if not classified:
            classified = [None, None, None]
        else:
            while len(classified) < 3:
                classified.append(None)
        classified[0] = True
        message = buildCellObservation(
            self.robotId,
            self.cell,
            self.heading,
            tuple(classified[:3]),
            beams,
            self.simTime(),
        )
        message["blocked"] = True
        self.messageBus.broadcast(message)

    def _maybeCreditCellEntry(self, payload: Optional[Dict]):

        if payload is None:
            payload = {}
        progress = float(payload.get("progress", 0.0) or 0.0)
        threshold = max(self.cellSizeM * 0.6, self.cellSizeM - 0.07)
        if progress < threshold:
            return False
        self._advanceCell()
        self._sampleAndBroadcastCell()
        return True

    def _classifyWalls(self, beams: Tuple[Optional[float], Optional[float], Optional[float]]):
        frontThresh = self._frontWallThreshold()
        sideThresh = self._sideWallThreshold()
        return (
            self._classify(beams[0], frontThresh),
            self._classify(beams[1], sideThresh),
            self._classify(beams[2], sideThresh),
        )

    def _frontWallThreshold(self) -> float:
        expected = self._expectedFrontClearance()
        return expected + self.controllerCfg.frontWallMarginM

    def _sideWallThreshold(self) -> float:
        expected = self._expectedSideClearance()
        return expected + self.controllerCfg.sideWallMarginM

    def _expectedFrontClearance(self) -> float:
        return max(0.0, self.cellSizeM * 0.5 - self.frontSensorOffsetM)

    def _expectedSideClearance(self) -> float:
        return max(0.0, self.cellSizeM * 0.5 - self.sideSensorOffsetM)

    def _classify(self, beam: Optional[float], threshold: float) -> Optional[bool]:

        if beam is None:
            return None
        deadzone = self.controllerCfg.mapVisual.wallClassifyDeadzoneM
        if beam <= threshold - deadzone:
            return True
        if beam >= threshold + deadzone:
            return False
        return None

    def _maybeSendStatus(self):
        now = self.simTime()
        if now - self.lastStatus < self.statusInterval:
            return
        self.lastStatus = now
        packet = buildStatus(
            self.robotId,
            self.cell,
            self.heading,
            self._motionStateLabel(),
            len(self.commandQueue),
            now,
        )
        packet["active_command"] = None if not self.activeCommand else self.activeCommand.get("command_id")
        packet["busy"] = self.motion.isBusy()
        self.messageBus.broadcast(packet)

    def _motionStateLabel(self) -> str:
        names = {
            self.motion.idle: "IDLE",
            self.motion.drive: "DRIVE",
            self.motion.turn: "TURN",
            self.motion.settle: "SETTLE",
        }
        return names.get(self.motion.state, "UNK")

    def _renderMapSnapshot(self, packet: Dict):

        if self.mapDisplay is None:
            return
        cells = packet.get("cells")
        grid = int(packet.get("grid", self.gridN))
        if grid > 0:
            self._mapGridSize = grid
        if isinstance(cells, list) and cells:
            self._mapCellsCache = cells
        robots = packet.get("robots") or []
        if robots:
            self._robotTracks = robots
        self._renderDisplay()

    def _handleRobotTracking(self, packet: Dict):

        robots = packet.get("robots") or []
        if not robots:
            return
        self._robotTracks = robots
        grid = int(packet.get("grid", self._mapGridSize))
        if grid > 0:
            self._mapGridSize = grid
        self._renderDisplay()

    def _renderDisplay(self):
        if self.mapDisplay is None:
            return
        cells = self._mapCellsCache
        grid = self._mapGridSize
        if not cells or grid <= 0:
            return
        width = int(self.mapDisplay.getWidth())
        height = int(self.mapDisplay.getHeight())
        if width <= 0 or height <= 0:
            return
        cellPx = max(1, min(width, height) // grid)
        gridPx = cellPx * grid
        offsetX = max(0, (width - gridPx) // 2)
        offsetY = max(0, (height - gridPx) // 2)
        self.mapDisplay.setColor(self._packColor((255, 255, 255)))
        self.mapDisplay.fillRectangle(0, 0, width, height)

        for rr in range(min(grid, len(cells))):
            row = cells[rr]
            if not isinstance(row, list):
                continue
            for cc in range(min(grid, len(row))):
                cell = row[cc] or {}
                if not cell.get("visited"):
                    continue
                visits = int(cell.get("visits", 1))
                self.mapDisplay.setColor(self._visitColor(visits))
                x, y = self._cellOrigin(rr, cc, offsetX, offsetY, cellPx, grid)
                self.mapDisplay.fillRectangle(x, y, cellPx, cellPx)

        grey = self._packColor((205, 205, 205))
        self.mapDisplay.setColor(grey)
        for rr in range(grid + 1):
            y = offsetY + rr * cellPx
            self.mapDisplay.drawLine(offsetX, y, offsetX + gridPx, y)
        for cc in range(grid + 1):
            x = offsetX + cc * cellPx
            self.mapDisplay.drawLine(x, offsetY, x, offsetY + gridPx)

        borderColor = self._packColor((0, 128, 144))
        self.mapDisplay.setColor(borderColor)
        border = max(1, cellPx // 8)
        for i in range(border):
            self.mapDisplay.drawRectangle(offsetX - i, offsetY - i, gridPx + 2 * i, gridPx + 2 * i)

        self._drawWalls(cells, offsetX, offsetY, cellPx, grid)
        self._drawRobots(offsetX, offsetY, cellPx, grid)
        self._drawBeams(self._robotTracks, offsetX, offsetY, cellPx, grid)

    def _displayRow(self, rr: int, grid: int) -> int:
        """Convert a maze row to a display row (Y-axis is inverted)."""
        return max(0, grid - 1 - rr)

    def _drawWalls(self, cells: List[List[Dict]], offsetX: int, offsetY: int, cellPx: int, grid: int):
        if self.mapDisplay is None or cellPx <= 0:
            return
        self.mapDisplay.setColor(self._packColor((0, 0, 0)))
        wallThickness = max(1, cellPx // 10)
        drawnEdges: Set[Tuple[int, int, int, int]] = set()
        maxRows = min(grid, len(cells))
        for rr in range(maxRows):
            row = cells[rr]
            if not isinstance(row, list):
                continue
            maxCols = min(grid, len(row))
            for cc in range(maxCols):
                cell = row[cc] or {}
                walls = cell.get("walls") or [-1, -1, -1, -1]
                for side, flag in enumerate(walls[:4]):
                    if flag != 1:
                        continue
                    key = self._edgeKey(rr, cc, side, grid)
                    if key in drawnEdges:
                        continue
                    drawnEdges.add(key)
                    seg = self._wallSegmentCoords(rr, cc, side, offsetX, offsetY, cellPx, grid)
                    if seg is None:
                        continue
                    x1, y1, x2, y2 = seg
                    self._drawWallSegment(x1, y1, x2, y2, wallThickness)

    def _drawRobots(self, offsetX: int, offsetY: int, cellPx: int, grid: int):
        if self.mapDisplay is None or cellPx <= 0:
            return
        for meta in self._robotTracks:
            cell = meta.get("cell") or [0, 0]
            rr = int(cell[0])
            cc = int(cell[1])
            if not (0 <= rr < grid and 0 <= cc < grid):
                continue
            cx = offsetX + int(cc * cellPx + cellPx * 0.5)
            cy = offsetY + int(self._displayRow(rr, grid) * cellPx + cellPx * 0.5)
            size = max(3, int(cellPx * 0.38))
            half = size // 2
            color = self._packColor(self._robotColor(meta.get("id", "")))
            self.mapDisplay.setColor(color)
            self.mapDisplay.fillRectangle(cx - half, cy - half, size, size)
            self.mapDisplay.setColor(self._packColor((25, 25, 25)))
            self.mapDisplay.drawRectangle(cx - half, cy - half, size, size)
            heading = int(meta.get("heading", 0)) % 4
            dx, dy = self._headingVector(heading)
            self.mapDisplay.drawLine(cx, cy, cx + int(dx * size * 0.6), cy + int(dy * size * 0.6))

    def _headingVector(self, heading: int) -> Tuple[int, int]:
        lookup = {
            n: (0, -1),
            e: (1, 0),
            s: (0, 1),
            w: (-1, 0),
        }
        return lookup.get(int(heading) % 4, (0, -1))

    def _drawBeams(self, robots: List[Dict], offsetX: int, offsetY: int, cellPx: int, grid: int):
        if self.mapDisplay is None or cellPx <= 0 or self.cellSizeM <= 0:
            return
        pxPerMeter = cellPx / float(self.cellSizeM)
        for meta in robots:
            beams = meta.get("beams") or (None, None, None)
            cell = meta.get("cell") or [0, 0]
            rr = int(cell[0])
            cc = int(cell[1])
            if not (0 <= rr < grid and 0 <= cc < grid):
                continue
            cx = offsetX + int(cc * cellPx + cellPx * 0.5)
            cy = offsetY + int(self._displayRow(rr, grid) * cellPx + cellPx * 0.5)
            heading = int(meta.get("heading", 0)) % 4
            dirs = [heading, (heading + 3) % 4, (heading + 1) % 4]
            for beam, localHeading in zip(beams, dirs):
                if beam is None:
                    continue
                length = max(0.0, float(beam)) * pxPerMeter
                dx, dy = self._headingVector(localHeading)
                ex = int(cx + dx * length)
                ey = int(cy + dy * length)
                self.mapDisplay.setColor(self._packColor((0, 120, 255)))
                self.mapDisplay.drawLine(cx, cy, ex, ey)

    def _visitColor(self, visits: int) -> int:

        low = self.controllerCfg.mapVisual.visitColorLow
        high = self.controllerCfg.mapVisual.visitColorHigh
        vmax = max(1, self.controllerCfg.mapVisual.visitColorMax)
        t = max(0.0, min(1.0, float(visits) / float(vmax)))
        rgb = tuple(int(low[i] + (high[i] - low[i]) * t) for i in range(3))
        return self._packColor(rgb)

    def _cellOrigin(self, rr: int, cc: int, offsetX: int, offsetY: int, cellPx: int, grid: int) -> Tuple[int, int]:
        x = offsetX + cc * cellPx
        y = offsetY + self._displayRow(rr, grid) * cellPx
        return x, y

    def _edgeKey(self, rr: int, cc: int, side: int, grid: int) -> Tuple[int, int, int, int]:
        nr, nc = self._neighborCell(rr, cc, side)
        if 0 <= nr < grid and 0 <= nc < grid:
            if (nr, nc) < (rr, cc):
                rr, cc, nr, nc = nr, nc, rr, cc
            return (rr, cc, nr, nc)
        return (rr, cc, -1 - abs(side), side)

    def _neighborCell(self, rr: int, cc: int, side: int) -> Tuple[int, int]:
        delta = {
            n: (+1, 0),
            e: (0, +1),
            s: (-1, 0),
            w: (0, -1),
        }
        dr, dc = delta.get(side, (0, 0))
        return rr + dr, cc + dc

    def _wallSegmentCoords(
        self,
        rr: int,
        cc: int,
        side: int,
        offsetX: int,
        offsetY: int,
        cellPx: int,
        grid: int,
    ) -> Optional[Tuple[int, int, int, int]]:
        x, y = self._cellOrigin(rr, cc, offsetX, offsetY, cellPx, grid)
        left = x
        right = x + cellPx
        top = y
        bottom = y + cellPx
        if side == n:
            return left, top, right, top
        if side == e:
            return right, top, right, bottom
        if side == s:
            return left, bottom, right, bottom
        if side == w:
            return left, top, left, bottom
        return None

    def _drawWallSegment(self, x1: int, y1: int, x2: int, y2: int, thickness: int):
        if thickness <= 1 or (x1 == x2 and y1 == y2):
            self.mapDisplay.drawLine(x1, y1, x2, y2)
            return
        half = max(0, thickness // 2)
        if x1 == x2:
            for dx in range(-half, half + 1):
                self.mapDisplay.drawLine(x1 + dx, y1, x2 + dx, y2)
        elif y1 == y2:
            for dy in range(-half, half + 1):
                self.mapDisplay.drawLine(x1, y1 + dy, x2, y2 + dy)
        else:
            self.mapDisplay.drawLine(x1, y1, x2, y2)

    def _robotColor(self, robotId: str) -> Tuple[int, int, int]:

        if robotId == self.robotId:
            return (255, 92, 92)
        palette = [
            (92, 160, 255),
            (255, 173, 66),
            (156, 115, 255),
            (255, 140, 187),
        ]
        if not palette:
            return (120, 120, 120)
        idx = sum(ord(ch) for ch in str(robotId)) % len(palette)
        return palette[idx]

    def _blankMapCells(self, grid: int) -> List[List[Dict]]:
        return [[{"walls": [0, 0, 0, 0], "visited": False, "visits": 0} for _ in range(grid)] for _ in range(grid)]

    def _updateLocalTrack(self):
        if not self.displayHostEnabled or self.mapDisplay is None:
            return
        beams = self.sensors.beams()
        target = None
        for meta in self._robotTracks:
            if meta.get("id") == self.robotId:
                target = meta
                break
        if target is None:
            target = {"id": self.robotId}
            self._robotTracks.append(target)
        target["cell"] = [self.cell[0], self.cell[1]]
        target["heading"] = self.heading
        target["beams"] = list(beams)

    def _maybeRefreshDisplay(self):
        if self.mapDisplay is None or not self._mapCellsCache:
            return
        if self.displayRefreshInterval <= 0.0:
            self._renderDisplay()
            return
        now = self.simTime()
        if now - self._lastDisplayRefresh >= self.displayRefreshInterval:
            self._lastDisplayRefresh = now
            self._renderDisplay()

    def _packColor(self, rgb: Tuple[int, int, int]) -> int:

        r = max(0, min(255, int(rgb[0])))
        g = max(0, min(255, int(rgb[1])))
        b = max(0, min(255, int(rgb[2])))
        return (r << 16) | (g << 8) | b

    def _sendImmediateComplete(self, command: Optional[Dict], reason: str):

        if not command:
            return
        payload = buildMotionComplete(
            self.robotId,
            command.get("command_id", f"noop-{uuid.uuid4()}"),
            command.get("action", "unknown"),
            self.cell,
            self.heading,
            True,
            self.simTime(),
            reason=reason,
        )
        self.messageBus.broadcast(payload)

    def _sendComplete(self, command: Optional[Dict], action: str, success: bool, details: Optional[Dict] = None):

        if command is None:
            return
        payload = buildMotionComplete(
            self.robotId,
            command.get("command_id", f"cmd-{uuid.uuid4()}"),
            action,
            self.cell,
            self.heading,
            success,
            self.simTime(),
            **(details or {}),
        )
        self.messageBus.broadcast(payload)


def runRobotAgent(args: Dict[str, str]):

    agent = RobotAgent(args)
    agent.run()
