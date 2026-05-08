from __future__ import annotations
import os
import sys
sys.path.append(os.path.dirname(__file__))
from utils import parseArgs


def main():
    args = parseArgs(sys.argv[1:])
    role = args.get("role", "robot").lower()
    if role == "central":
        try:
            from .centralController import runCentralController
        except ImportError:
            from centralController import runCentralController
        runCentralController(args)
    else:
        try:
            from .robotAgent import runRobotAgent
        except ImportError:
            from robotAgent import runRobotAgent
        runRobotAgent(args)


if __name__ == "__main__":
    main()
