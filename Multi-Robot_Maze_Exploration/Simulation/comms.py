import json
from typing import Callable, Dict, Optional

class MessageBus:

    def __init__(
        self,
        robot,
        timeStepMs: int,
        emitterName: Optional[str] = None,
        receiverName: Optional[str] = None,
    ) -> None:

        self.robot = robot
        self.timeStepMs: int = timeStepMs
        self.emitter = self._initDevice(emitterName or "radioEmitter")
        self.receiver = self._initDevice(receiverName or "radioReceiver", isReceiver=True)

    def _initDevice(self, name: str, isReceiver: bool = False):

        if name is None:
            return None
        try:
            device = self.robot.getDevice(name)
        except Exception:
            return None
        if isReceiver and device is not None:
            try:
                device.enable(self.timeStepMs)
            except Exception:
                return None
        return device

    def available(self) -> bool:

        return self.emitter is not None and self.receiver is not None

    def broadcast(self, payload: Dict) -> None:

        if self.emitter is None:
            return
        try:
            data = json.dumps(payload).encode("utf-8")
            self.emitter.send(data)
        except Exception as e:
            print(f"[WARN] MessageBus.send() failed: {e}")

    def poll(self, handler: Callable[[Dict], None]) -> None:

        if self.receiver is None:
            return
        try:
            while self.receiver.getQueueLength() > 0:
                rawString = None
                try:
                    rawString = self.receiver.getString()
                except Exception:
                    rawString = None
                if rawString is None:
                    rawData = self.receiver.getData()
                    if isinstance(rawData, bytes):
                        rawString = rawData.decode("utf-8", errors="ignore")
                    else:
                        rawString = str(rawData)
                self.receiver.nextPacket()
                try:
                    message = json.loads(rawString)
                except Exception:
                    continue
                handler(message)
        except Exception as e:
            print(f"[WARN] MessageBus.poll() failed: {e}")


__all__ = ["MessageBus"]
