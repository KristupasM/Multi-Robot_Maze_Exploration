from __future__ import annotations
from dataclasses import dataclass
from enum import Enum
from typing import Dict, Iterable, Optional, Sequence, Tuple

CellCoord = Tuple[int, int]
BeamTriplet = Tuple[Optional[float], Optional[float], Optional[float]]


class MessageType(str, Enum):
    status = "robot_status"
    motionCommand = "motion_command"
    motionComplete = "motion_complete"
    cellObservation = "cell_observation"
    controllerAnnounce = "controller_announce"
    robotHello = "robot_hello"
    mapSnapshot = "map_snapshot"
    robotTracking = "robot_tracking"


class MotionAction(str, Enum):
    drive = "drive"
    turn = "turn"
    stop = "stop"


@dataclass
class MotionCommand:
    commandId: str
    action: str
    robotId: str
    payload: Dict

    def toPacket(self) -> Dict:
        packet = {
            "type": MessageType.motionCommand,
            "command_id": self.commandId,
            "action": self.action,
            "robot_id": self.robotId,
        }
        packet.update(self.payload)
        return packet


def cellTuple(cell: Sequence[int]) -> CellCoord:

    if isinstance(cell, (list, tuple)) and len(cell) == 2:
        return int(cell[0]), int(cell[1])
    raise ValueError(f"Invalid cell payload: {cell}")


def buildStatus(
    robotId: str,
    cell: CellCoord,
    heading: int,
    motionState: str,
    queueLen: int,
    timestamp: float,
    **extra,
) -> Dict:

    payload: Dict = {
        "type": MessageType.status,
        "robot_id": robotId,
        "cell": [cell[0], cell[1]],
        "heading": int(heading),
        "motion_state": motionState,
        "queue_len": int(queueLen),
        "time": float(timestamp),
    }
    payload.update(extra)
    return payload


def buildMotionComplete(
    robotId: str,
    commandId: str,
    action: str,
    cell: CellCoord,
    heading: int,
    success: bool,
    timestamp: float,
    **details,
) -> Dict:

    payload: Dict = {
        "type": MessageType.motionComplete,
        "robot_id": robotId,
        "command_id": commandId,
        "action": action,
        "success": bool(success),
        "cell": [cell[0], cell[1]],
        "heading": int(heading),
        "time": float(timestamp),
    }
    payload.update(details)
    return payload


def buildCellObservation(
    robotId: str,
    cell: CellCoord,
    heading: int,
    wallsFrontLeftRight: Sequence[Optional[bool]],
    beams: BeamTriplet,
    timestamp: float,
) -> Dict:

    return {
        "type": MessageType.cellObservation,
        "robot_id": robotId,
        "cell": [cell[0], cell[1]],
        "heading": int(heading),
        "walls": [
            None if wallsFrontLeftRight[0] is None else bool(wallsFrontLeftRight[0]),
            None if wallsFrontLeftRight[1] is None else bool(wallsFrontLeftRight[1]),
            None if wallsFrontLeftRight[2] is None else bool(wallsFrontLeftRight[2]),
        ],
        "beams": [
            None if beams[0] is None else float(beams[0]),
            None if beams[1] is None else float(beams[1]),
            None if beams[2] is None else float(beams[2]),
        ],
        "time": float(timestamp),
    }


def packetTargetsRobot(packet: Dict, robotId: str) -> bool:

    target = packet.get("robot_id")
    if target is None:
        return True
    if target == "*" or target == "broadcast":
        return True
    return target == robotId


def iterCells(seq: Iterable[Sequence[int]]) -> Iterable[CellCoord]:

    for item in seq:
        try:
            yield cellTuple(item)
        except ValueError:
            continue
