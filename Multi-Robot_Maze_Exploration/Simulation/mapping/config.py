import json
import os
from dataclasses import dataclass, field
from typing import Optional, Tuple


@dataclass(frozen=True)
class MapConfig:

    gridSize: int
    visitColorLow: Tuple[int, int, int] = (224, 252, 224)
    visitColorHigh: Tuple[int, int, int] = (8, 120, 8)
    visitColorMax: int = 8
    wallClassifyDeadzoneM: float = 0.01
    frontWallThreshM: float = 0.130
    sideWallThreshM: float = 0.135


@dataclass(frozen=True)
class TelemetryConfig:

    level: str = "info"
    includeTimestamps: bool = True
    includeCellIds: bool = True


@dataclass(frozen=True)
class MotionConfig:

    driveSpeedMS: float = 0.30
    headingKp: float = 2.2
    driveTolM: float = 0.003
    turnKp: float = 1.5
    turnMaxW: float = 1.5
    turnTolDeg: float = 0.6
    turnStableSteps: int = 3
    forwardSign: int = 1
    turnSign: int = 1
    cellSizeM: float = 0.25
    wheelRadiusM: float = 0.03375
    frontSensorOffsetM: float = 0.055
    sideSensorOffsetM: float = 0.028
    frontStopDistanceM: Optional[float] = None


@dataclass(frozen=True)
class PlannerDefaults:

    defaultAlgo: str = "dfs"


@dataclass(frozen=True)
class MapVisualConfig:

    visitColorLow: Tuple[int, int, int] = (224, 252, 224)
    visitColorHigh: Tuple[int, int, int] = (8, 120, 8)
    visitColorMax: int = 8
    wallClassifyDeadzoneM: float = 0.01


@dataclass(frozen=True)
class CoordinationConfig:

    frontierClaimTtlS: float = 5.0
    frontierClaimBroadcastIntervalS: float = 2.0
    reservationTtlS: float = 1.5


@dataclass(frozen=True)
class ControllerConfig:

    gridSize: int
    logging: TelemetryConfig = field(default_factory=TelemetryConfig)
    motion: MotionConfig = field(default_factory=MotionConfig)
    planner: PlannerDefaults = field(default_factory=PlannerDefaults)
    mapVisual: MapVisualConfig = field(default_factory=MapVisualConfig)
    coordination: CoordinationConfig = field(default_factory=CoordinationConfig)
    frontWallMarginM: float = 0.03
    sideWallMarginM: float = 0.03

    def toMapConfig(self, frontThreshM: float, sideThreshM: float) -> MapConfig:

        return MapConfig(
            gridSize=self.gridSize,
            visitColorLow=self.mapVisual.visitColorLow,
            visitColorHigh=self.mapVisual.visitColorHigh,
            visitColorMax=self.mapVisual.visitColorMax,
            wallClassifyDeadzoneM=self.mapVisual.wallClassifyDeadzoneM,
            frontWallThreshM=frontThreshM,
            sideWallThreshM=sideThreshM,
        )

DEFAULT_MAP_CONFIG: MapConfig = MapConfig(gridSize=4)
DEFAULT_CONTROLLER_CONFIG: ControllerConfig = ControllerConfig(gridSize=4)


def _parseTuple3(value: object, fallback: Tuple[int, int, int]) -> Tuple[int, int, int]:

    if value is None:
        return fallback
    if isinstance(value, (list, tuple)) and len(value) == 3:
        return (int(value[0]), int(value[1]), int(value[2]))
    return fallback


def loadControllerConfig(
    configPath: Optional[str] = None,
    gridOverride: Optional[str] = None,
) -> ControllerConfig:

    data: dict = {}
    if configPath:
        expandedPath = os.path.expanduser(configPath)
        if os.path.isfile(expandedPath):
            with open(expandedPath, "r", encoding="utf-8") as fileHandle:
                data = json.load(fileHandle)

    gridSize = DEFAULT_CONTROLLER_CONFIG.gridSize
    if "grid_size" in data:
        gridSize = int(data["grid_size"])
    if gridOverride is not None:
        gridSize = int(gridOverride)

    loggingData = data.get("logging", {})
    loggingCfg = TelemetryConfig(
        level=str(loggingData.get("level", DEFAULT_CONTROLLER_CONFIG.logging.level)).lower(),
        includeTimestamps=bool(
            loggingData.get("include_timestamps", DEFAULT_CONTROLLER_CONFIG.logging.includeTimestamps)
        ),
        includeCellIds=bool(
            loggingData.get("include_cell_ids", DEFAULT_CONTROLLER_CONFIG.logging.includeCellIds)
        ),
    )

    motionData = data.get("motion", {})
    motionCfg = MotionConfig(
        driveSpeedMS=float(motionData.get("drive_speed_m_s", DEFAULT_CONTROLLER_CONFIG.motion.driveSpeedMS)),
        headingKp=float(motionData.get("heading_kp", DEFAULT_CONTROLLER_CONFIG.motion.headingKp)),
        driveTolM=float(motionData.get("drive_tol_m", DEFAULT_CONTROLLER_CONFIG.motion.driveTolM)),
        turnKp=float(motionData.get("turn_kp", DEFAULT_CONTROLLER_CONFIG.motion.turnKp)),
        turnMaxW=float(motionData.get("turn_max_w", DEFAULT_CONTROLLER_CONFIG.motion.turnMaxW)),
        turnTolDeg=float(motionData.get("turn_tol_deg", DEFAULT_CONTROLLER_CONFIG.motion.turnTolDeg)),
        turnStableSteps=int(motionData.get("turn_stable_steps", DEFAULT_CONTROLLER_CONFIG.motion.turnStableSteps)),
        forwardSign=int(motionData.get("forward_sign", DEFAULT_CONTROLLER_CONFIG.motion.forwardSign)),
        turnSign=int(motionData.get("turn_sign", DEFAULT_CONTROLLER_CONFIG.motion.turnSign)),
        cellSizeM=float(motionData.get("cell_size_m", DEFAULT_CONTROLLER_CONFIG.motion.cellSizeM)),
        wheelRadiusM=float(motionData.get("wheel_radius_m", DEFAULT_CONTROLLER_CONFIG.motion.wheelRadiusM)),
        frontSensorOffsetM=float(
            motionData.get("front_sensor_offset_m", DEFAULT_CONTROLLER_CONFIG.motion.frontSensorOffsetM)
        ),
        sideSensorOffsetM=float(
            motionData.get("side_sensor_offset_m", DEFAULT_CONTROLLER_CONFIG.motion.sideSensorOffsetM)
        ),
        frontStopDistanceM=(
            None
            if motionData.get("front_stop_distance_m") is None
            else float(motionData.get("front_stop_distance_m"))
        ),
    )

    plannerData = data.get("planner", {})
    plannerCfg = PlannerDefaults(
        defaultAlgo=str(
            plannerData.get("default_algo", DEFAULT_CONTROLLER_CONFIG.planner.defaultAlgo)
        ).lower(),
    )

    mappingData = data.get("mapping", {})
    mapVisualCfg = MapVisualConfig(
        visitColorLow=_parseTuple3(
            mappingData.get("visit_color_low"), DEFAULT_CONTROLLER_CONFIG.mapVisual.visitColorLow
        ),
        visitColorHigh=_parseTuple3(
            mappingData.get("visit_color_high"), DEFAULT_CONTROLLER_CONFIG.mapVisual.visitColorHigh
        ),
        visitColorMax=int(
            mappingData.get("visit_color_max", DEFAULT_CONTROLLER_CONFIG.mapVisual.visitColorMax)
        ),
        wallClassifyDeadzoneM=float(
            mappingData.get("wall_classify_deadzone_m", DEFAULT_CONTROLLER_CONFIG.mapVisual.wallClassifyDeadzoneM)
        ),
    )

    coordData = data.get("coordination", {})
    coordinationCfg = CoordinationConfig(
        frontierClaimTtlS=float(
            coordData.get("frontier_claim_ttl_s", DEFAULT_CONTROLLER_CONFIG.coordination.frontierClaimTtlS)
        ),
        frontierClaimBroadcastIntervalS=float(
            coordData.get(
                "frontier_claim_broadcast_interval_s",
                DEFAULT_CONTROLLER_CONFIG.coordination.frontierClaimBroadcastIntervalS,
            )
        ),
        reservationTtlS=float(
            coordData.get("reservation_ttl_s", DEFAULT_CONTROLLER_CONFIG.coordination.reservationTtlS)
        ),
    )

    wallMarginShared = data.get("wall_margin_m")
    frontMargin = float(
        data.get(
            "front_wall_margin_m",
            wallMarginShared if wallMarginShared is not None else DEFAULT_CONTROLLER_CONFIG.frontWallMarginM,
        )
    )
    sideMargin = float(
        data.get(
            "side_wall_margin_m",
            wallMarginShared if wallMarginShared is not None else DEFAULT_CONTROLLER_CONFIG.sideWallMarginM,
        )
    )

    return ControllerConfig(
        gridSize=gridSize,
        logging=loggingCfg,
        motion=motionCfg,
        planner=plannerCfg,
        mapVisual=mapVisualCfg,
        coordination=coordinationCfg,
        frontWallMarginM=frontMargin,
        sideWallMarginM=sideMargin,
    )


__all__ = [
    "MapConfig",
    "TelemetryConfig",
    "MotionConfig",
    "PlannerDefaults",
    "MapVisualConfig",
    "CoordinationConfig",
    "ControllerConfig",
    "DEFAULT_MAP_CONFIG",
    "DEFAULT_CONTROLLER_CONFIG",
    "loadControllerConfig",
]
