from __future__ import annotations
import json
import socket
import threading
import time
from typing import Dict, List, Optional, Sequence, Tuple
from config import (
    CHAR_TO_DIR,
    DIR_TO_CHAR,
    DISPATCH_PERIOD_S,
    FRONT_WALL_MAX_M,
    FRONTIER_CLAIM_TTL_S,
    GRID_N,
    HELLO_TIMEOUT_S,
    RESERVATION_TTL_S,
    ROBOT_IDS,
    SIDE_WALL_MAX_M,
    VISIT_COLOR_HIGH,
    VISIT_COLOR_LOW,
    VISIT_COLOR_MAX,
)
from coordination import FrontierClaimRegistry, ReservationLedger, RobotRuntimeState
from frontier import FrontierPlanner, RealRobotAPI
from mazeMap import MazeMap


class RealController:
    """Central coordinator for real multi-robot maze exploration."""

    def __init__(self, grid_n: int = GRID_N):
        self.gridN = int(grid_n)
        self.map = MazeMap(self.gridN)
        self.ledger = ReservationLedger(RESERVATION_TTL_S)
        self.frontierClaims = FrontierClaimRegistry(FRONTIER_CLAIM_TTL_S)
        self.robots: Dict[int, RobotRuntimeState] = {rid: RobotRuntimeState(robotId=rid) for rid in ROBOT_IDS}
        self.lock = threading.RLock()
        self.running = False
        self.stopRequested = False
        self.startedAt = 0.0
        self.stepMode = True
        self.stepBudget = 0
        self.dispatchThread = threading.Thread(target=self._dispatchLoop, daemon=True)
        self.dispatchThread.start()

    def log(self, level: str, robot_id: object, msg: str):
        print(f"[{time.strftime('%H:%M:%S')}] {level} {robot_id}: {msg}")

    def resetRun(self, start_config: Dict[int, Dict], robot_count: int, step_mode: bool):
        with self.lock:
            self.gridN = int(self.gridN)
            self.map.reset()
            self.ledger = ReservationLedger(RESERVATION_TTL_S)
            self.frontierClaims = FrontierClaimRegistry(FRONTIER_CLAIM_TTL_S)
            self.running = True
            self.stopRequested = False
            self.startedAt = time.time()
            self.stepMode = bool(step_mode)
            self.stepBudget = 0
            enabled_ids = set(ROBOT_IDS[: max(0, min(len(ROBOT_IDS), int(robot_count)))])
            for rid, st in self.robots.items():
                cfg = start_config.get(rid, {})
                st.enabled = rid in enabled_ids
                st.cell = (int(cfg.get("row", 0)), int(cfg.get("col", 0)))
                st.heading = int(cfg.get("heading", 0)) % 4
                st.pendingSeq = None
                st.pendingCmd = None
                st.busy = False
                st.motionState = "IDLE"
                st.queueLen = 0
                st.initialised = False
                st.lastBeams = (None, None, None)
                st.lastStatus = {}
                st.reservedToken = None
                st.wantsStop = False
                st.waitingSince = 0.0
                st.pendingMoveDest = None
                st.poseCorrectionPending = False
                st.correctionSetpose = False
                st.planner = FrontierPlanner(RealRobotAPI(self, rid)) if st.enabled else None
                if st.enabled:
                    self.map.markEntered(st.cell[0], st.cell[1])
            for rid, st in self.robots.items():
                if st.enabled and st.connected:
                    self.sendSetpose(rid, st.cell[0], st.cell[1], st.heading)

    def stopRun(self):
        with self.lock:
            self.running = False
            self.stopRequested = True
            self.stepBudget = 0
            for rid in ROBOT_IDS:
                self.sendStop(rid)

    def allowOneStep(self) -> Dict[str, object]:
        with self.lock:
            if not self.running or self.stopRequested:
                return {"ok": False, "error": "controller not running"}
            self.stepBudget += 1
            return {"ok": True, "step_budget": self.stepBudget}

    def onRobotConnected(self, rid: int, conn: socket.socket):
        with self.lock:
            st = self.robots[rid]
            old = st.conn
            if old and old is not conn:
                try:
                    old.close()
                except Exception as e:
                    print(f"[WARN] Could not close old socket for robot {rid}: {e}")
            st.conn = conn
            st.connected = True
            st.lastContact = time.time()
            self.log("INFO", rid, "robot connected")
            if self.running and st.enabled:
                self.sendSetpose(rid, st.cell[0], st.cell[1], st.heading)

    def onRobotDisconnected(self, rid: int, conn: socket.socket):
        with self.lock:
            st = self.robots[rid]
            if st.conn is conn:
                st.conn = None
                st.connected = False
                st.busy = False
                st.pendingSeq = None
                st.pendingCmd = None
                st.pendingMoveDest = None
                self.log("WARN", rid, "robot disconnected")

    def _classifyWall(self, beam_m: Optional[float], threshold_m: float) -> Optional[bool]:
        if beam_m is None:
            return None
        try:
            v = float(beam_m)
        except Exception:
            return None
        if v < 0:
            return None
        return v <= threshold_m

    def _observeFromStatus(self, st: RobotRuntimeState, msg: Dict):
        rr, cc = st.cell
        heading = st.heading
        self.map.markEntered(rr, cc)
        tof = msg.get("tof_m") or {}
        beam_f = tof.get("front")
        beam_l = tof.get("left")
        beam_r = tof.get("right")
        beams = (
            None if beam_f is None or beam_f < 0 else float(beam_f),
            None if beam_l is None or beam_l < 0 else float(beam_l),
            None if beam_r is None or beam_r < 0 else float(beam_r),
        )
        st.lastBeams = beams
        obsRaw = (
            self._classifyWall(beams[0], FRONT_WALL_MAX_M),
            self._classifyWall(beams[1], SIDE_WALL_MAX_M),
            self._classifyWall(beams[2], SIDE_WALL_MAX_M),
        )

        dirsObs = [heading, (heading + 3) % 4, (heading + 1) % 4]
        otherCells = set(self.remoteRobotCells(exclude=st.robotId))
        obs = tuple(
            None if self.map.neighbor(rr, cc, d) in otherCells else flag
            for flag, d in zip(obsRaw, dirsObs)
        )
        self.map.applyObservation(rr, cc, heading, obs)
        wallParts = []
        for flag, d, beam in zip(obs, dirsObs, beams):
            if flag is not None:
                status = "WALL" if flag else "open"
                beamStr = f"({beam:.3f}m)" if beam is not None else ""
                wallParts.append(f"{DIR_TO_CHAR[d]}={status}{beamStr}")
            elif self.map.neighbor(rr, cc, d) in otherCells:
                wallParts.append(f"{DIR_TO_CHAR[d]}=suppressed(robot)")
        self.log("INFO", st.robotId, f"walls at ({rr},{cc}): {', '.join(wallParts) if wallParts else 'none committed'}")

    def onStatus(self, rid: int, msg: Dict):
        with self.lock:
            st = self.robots[rid]
            st.lastContact = time.time()
            st.lastStatus = dict(msg)
            oldPendingSeq = st.pendingSeq
            oldPendingCmd = st.pendingCmd

            h = CHAR_TO_DIR.get(str(msg.get("heading", DIR_TO_CHAR[st.heading])).upper(), st.heading)
            st.heading = h
            st.initialised = True
            st.motionState = "IDLE"
            st.queueLen = 0

            seq = msg.get("cmd_seq")
            ackedPending = seq is not None and oldPendingSeq is not None and int(seq) == int(oldPendingSeq)

            needsPoseCorrection = False
            if oldPendingCmd == "MOVE" and not ackedPending:
                self.map.markEntered(st.cell[0], st.cell[1])
            elif ackedPending and oldPendingCmd == "MOVE":
                prevCell = st.cell
                if st.pendingMoveDest is not None:
                    st.cell = st.pendingMoveDest
                    st.pendingMoveDest = None
                else:
                    r = int(msg.get("r", st.cell[0]))
                    c = int(msg.get("c", st.cell[1]))
                    st.cell = (r, c)
                self.log("INFO", rid, f"MOVE ack seq={seq}: {prevCell} → {st.cell} heading {DIR_TO_CHAR[st.heading]}")
                self._observeFromStatus(st, msg)
            else:
                r = int(msg.get("r", st.cell[0]))
                c = int(msg.get("c", st.cell[1]))
                if ackedPending:
                    st.pendingMoveDest = None
                    if (r, c) != st.cell:
                        self.log("WARN", rid, f"POSITION MISMATCH after {oldPendingCmd} ack seq={seq}: server expected {st.cell} but firmware reports ({r},{c}) — correcting firmware via SETPOSE")
                        needsPoseCorrection = True
                    else:
                        st.cell = (r, c)
                    self.log("INFO", rid, f"{oldPendingCmd} ack seq={seq}: at ({r},{c}) heading {DIR_TO_CHAR[st.heading]}")
                else:
                    if oldPendingSeq is None:
                        st.cell = (r, c)
                        self.map.markEntered(st.cell[0], st.cell[1])
                    return
                self.map.markEntered(st.cell[0], st.cell[1])
                if ackedPending and oldPendingCmd == "SETPOSE":
                    if not st.correctionSetpose:
                        self._observeFromStatus(st, msg)
                    st.correctionSetpose = False
                elif ackedPending and oldPendingCmd in ("LEFT", "RIGHT", "AROUND"):
                    self._observeFromStatus(st, msg)

            if ackedPending:
                if st.reservedToken is not None:
                    self.ledger.release(st.reservedToken)
                    st.reservedToken = None
                st.pendingSeq = None
                st.pendingCmd = None
                st.busy = False
            elif st.pendingSeq is None:
                st.busy = False

            if needsPoseCorrection:
                st.poseCorrectionPending = True
                st.busy = True

    def _sendLine(self, rid: int, line: str) -> Tuple[bool, str]:
        st = self.robots[rid]
        conn = st.conn
        if conn is None:
            return False, f"Robot {rid} not connected"
        try:
            conn.sendall(line.encode())
            return True, line.strip()
        except Exception as e:
            st.conn = None
            st.connected = False
            return False, str(e)

    def sendSetpose(self, rid: int, row: int, col: int, heading: int) -> bool:
        st = self.robots[rid]
        seq = st.nextSeq()
        line = f"CMD {seq} SETPOSE {int(row)} {int(col)} {DIR_TO_CHAR[int(heading)%4]}\n"
        ok, _ = self._sendLine(rid, line)
        if ok:
            st.pendingSeq = seq
            st.pendingCmd = "SETPOSE"
            st.busy = True
        return ok

    def sendStop(self, rid: int) -> bool:
        st = self.robots[rid]
        if st.conn is None:
            return False
        seq = st.nextSeq()
        line = f"CMD {seq} STOP\n"
        ok, _ = self._sendLine(rid, line)
        if ok:
            st.pendingSeq = seq
            st.pendingCmd = "STOP"
            st.busy = True
        return ok

    def requestTurn(self, rid: int, targetHeading: int) -> bool:
        st = self.robots[rid]
        if st.busy or st.pendingSeq is not None:
            return False
        cur = st.heading % 4
        tgt = int(targetHeading) % 4
        delta = (tgt - cur) % 4
        if delta == 0:
            return True
        cmd = {1: "RIGHT", 2: "AROUND", 3: "LEFT"}[delta]
        seq = st.nextSeq()
        ok, _ = self._sendLine(rid, f"CMD {seq} {cmd}\n")
        if ok:
            self.log("INFO", rid, f"TURN dispatch seq={seq}: {DIR_TO_CHAR[cur]} → {DIR_TO_CHAR[tgt]} ({cmd}) at {st.cell}")
            st.pendingSeq = seq
            st.pendingCmd = cmd
            st.busy = True
        return ok

    def _projectDrivePath(self, st: RobotRuntimeState, cells: int) -> List[Tuple[int, int]]:
        out = []
        rr, cc = st.cell
        for _ in range(max(1, int(cells))):
            rr, cc = self.map.neighbor(rr, cc, st.heading)
            if not self.map.inBounds(rr, cc):
                return []
            out.append((rr, cc))
        return out

    def _blockingRobot(self, pathCells: Sequence[Tuple[int, int]], requester: int) -> Optional[int]:
        wanted = set(pathCells)
        for rid, st in self.robots.items():
            if rid == requester or not st.enabled:
                continue
            if st.connected and st.cell in wanted:
                return rid
        return None

    def reserveCells(self, owner: int, cells, intent=None, ttl=None) -> Optional[str]:
        return self.ledger.reserve(str(owner), cells, intent=intent, ttl=ttl)

    def releaseReservation(self, token: Optional[str]):
        self.ledger.release(token)

    def reservationConflicts(self, cells) -> List[Dict]:
        return self.ledger.conflicts(cells)

    def remoteRobotCells(self, exclude: Optional[int] = None) -> List[Tuple[int, int]]:
        out = []
        for rid, st in self.robots.items():
            if rid == exclude or not st.enabled:
                continue
            if st.connected:
                out.append(st.cell)
        return out

    def claimFrontier(self, owner: int, cell: Tuple[int, int]):
        return self.frontierClaims.claim(str(owner), cell)

    def releaseFrontier(self, owner: int, cell: Tuple[int, int]):
        self.frontierClaims.release(str(owner), cell)

    def isFrontierClaimed(self, requester: int, cell: Tuple[int, int]) -> bool:
        return self.frontierClaims.isClaimed(cell, str(requester))

    def requestDrive(self, rid: int, cells: int = 1) -> bool:
        st = self.robots[rid]
        if st.busy or st.pendingSeq is not None:
            return False
        if self.map.wall(st.cell[0], st.cell[1], st.heading) == 1:
            return False
        pathCells = self._projectDrivePath(st, cells)
        if not pathCells:
            return False
        blocker = self._blockingRobot(pathCells, rid)
        if blocker is not None:
            return False
        conflicts = [c for c in self.reservationConflicts(pathCells) if c.get("owner") != str(rid)]
        if conflicts:
            return False
        seq = st.nextSeq()
        ok, _ = self._sendLine(rid, f"CMD {seq} MOVE {int(cells)}\n")
        if ok:
            self.log("INFO", rid, f"MOVE dispatch seq={seq}: {st.cell} → {pathCells[-1]} heading {DIR_TO_CHAR[st.heading]}")
            st.pendingSeq = seq
            st.pendingCmd = "MOVE"
            st.busy = True
            st.pendingMoveDest = pathCells[-1]
            token = self.reserveCells(rid, pathCells, intent=f"drive-{rid}-{seq}", ttl=RESERVATION_TTL_S * max(1, int(cells)))
            st.reservedToken = token
        return ok

    def _dispatchLoop(self):
        while True:
            time.sleep(DISPATCH_PERIOD_S)
            with self.lock:
                if not self.running or self.stopRequested:
                    continue

                activeAny = False
                stepRemaining = self.stepBudget if self.stepMode else None
                anyDispatchedThisTick = False

                for rid, st in self.robots.items():
                    if not st.enabled or not st.connected or not st.initialised:
                        continue

                    if st.poseCorrectionPending and st.pendingSeq is None:
                        st.poseCorrectionPending = False
                        st.correctionSetpose = True
                        self.sendSetpose(rid, st.cell[0], st.cell[1], st.heading)
                        continue

                    planner = st.planner
                    if planner is None:
                        continue
                    activeAny = True

                    if self.stepMode and stepRemaining is not None and stepRemaining <= 0:
                        break

                    beforePending = st.pendingSeq
                    beforeBusy = st.busy
                    try:
                        planner.update()
                    except Exception as e:
                        self.log("ERROR", rid, f"planner exception: {e}")
                        continue

                    dispatched = (beforePending is None and st.pendingSeq is not None) or (not beforeBusy and st.busy and st.pendingSeq is not None)
                    if self.stepMode and dispatched:
                        anyDispatchedThisTick = True

                if self.stepMode and anyDispatchedThisTick:
                    self.stepBudget = max(0, self.stepBudget - 1)

                allPlannersDone = activeAny and all(
                    st.planner is not None and st.planner.done
                    for st in self.robots.values()
                    if st.enabled and st.connected and st.initialised
                )
                if activeAny and (self.map.allCellsVisited() or allPlannersDone):
                    self.log("INFO", "controller", "coverage complete; stopping run")
                    self.running = False
                    self.stopRequested = True
                    self.stepBudget = 0
                    for rid in ROBOT_IDS:
                        self.sendStop(rid)

    def snapshot(self) -> Dict:
        with self.lock:
            robotsPayload = []
            for rid in ROBOT_IDS:
                st = self.robots[rid]
                robotsPayload.append({
                    "id": rid,
                    "connected": st.connected,
                    "enabled": st.enabled,
                    "cell": [st.cell[0], st.cell[1]],
                    "heading": st.heading,
                    "heading_char": DIR_TO_CHAR[st.heading],
                    "busy": st.busy,
                    "pending_seq": st.pendingSeq,
                    "pending_cmd": st.pendingCmd,
                    "motion_state": st.motionState,
                    "queue_len": st.queueLen,
                    "initialised": st.initialised,
                    "last_contact": st.lastContact,
                    "beams": list(st.lastBeams),
                    "status": st.lastStatus,
                })
            return {
                "running": self.running,
                "stop_requested": self.stopRequested,
                "grid": self.gridN,
                "step_mode": self.stepMode,
                "step_budget": self.stepBudget,
                "cells": self.map.snapshot(),
                "robots": robotsPayload,
                "frontier_claims": self.frontierClaims.snapshot(),
                "reservations": self.ledger.snapshot(),
                "server_time": time.time(),
                "thresholds": {
                    "front_wall_max_m": FRONT_WALL_MAX_M,
                    "side_wall_max_m": SIDE_WALL_MAX_M,
                },
                "style": {
                    "visit_low": list(VISIT_COLOR_LOW),
                    "visit_high": list(VISIT_COLOR_HIGH),
                    "visit_max": VISIT_COLOR_MAX,
                },
            }

# TCP SERVER
def handleRobot(conn: socket.socket, addr, controller: RealController):
    rid: Optional[int] = None
    buf = ""
    print(f"[TCP] connection from {addr} waiting for hello")
    try:
        conn.settimeout(HELLO_TIMEOUT_S)
        while rid is None:
            data = conn.recv(1024)
            if not data:
                return
            buf += data.decode(errors="replace")
            while "\n" in buf:
                line, buf = buf.split("\n", 1)
                line = line.strip()
                if not line:
                    continue
                try:
                    msg = json.loads(line)
                except json.JSONDecodeError:
                    continue
                if msg.get("type") == "hello":
                    rid0 = int(msg.get("robot", -1))
                    if rid0 not in ROBOT_IDS:
                        print(f"[TCP] rejecting unknown robot id {rid0} from {addr}")
                        return
                    rid = rid0
                    controller.onRobotConnected(rid, conn)
                    break

        conn.settimeout(None)
        while True:
            data = conn.recv(1024)
            if not data:
                break
            buf += data.decode(errors="replace")
            while "\n" in buf:
                line, buf = buf.split("\n", 1)
                line = line.strip()
                if not line:
                    continue
                try:
                    msg = json.loads(line)
                except json.JSONDecodeError:
                    continue
                if msg.get("type") == "status" and rid is not None:
                    controller.onStatus(rid, msg)
                    seq = msg.get("cmd_seq", 0)
                    try:
                        conn.sendall(f"ACK {int(seq)}\n".encode())
                    except Exception as e:
                        print(f"[WARN] Could not send ACK to robot {rid}: {e}")
    except Exception as e:
        print(f"[TCP] robot {rid or '?'} error: {e}")
    finally:
        if rid is not None:
            controller.onRobotDisconnected(rid, conn)
        try:
            conn.close()
        except Exception as e:
            print(f"[WARN] Could not close connection for robot {rid}: {e}")


def tcpServer(controller: RealController):
    from config import TCP_HOST, TCP_PORT
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((TCP_HOST, TCP_PORT))
    srv.listen(8)
    print(f"[TCP] listening on {TCP_HOST}:{TCP_PORT}")
    while True:
        conn, addr = srv.accept()
        threading.Thread(target=handleRobot, args=(conn, addr, controller), daemon=True).start()
