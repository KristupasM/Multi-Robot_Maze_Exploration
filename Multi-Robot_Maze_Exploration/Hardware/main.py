#!/usr/bin/env python3
import threading
import time

from config import HTTP_PORT, TCP_HOST, TCP_PORT
from controller import RealController, tcpServer
from webUI import httpServer

if __name__ == "__main__":
    controller = RealController()

    print("=" * 60)
    print(f"Robot TCP server  : {TCP_HOST}:{TCP_PORT}")
    print(f"Browser UI        : http://localhost:{HTTP_PORT}")
    print("=" * 60)

    threading.Thread(target=tcpServer, args=(controller,), daemon=True).start()
    threading.Thread(target=httpServer, args=(controller,), daemon=True).start()

    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("\nShutting down.")
