#!/usr/bin/env python3
"""
ASDA-A2 style Modbus TCP simulator using pyModbusTCP.

Exposes holding registers (all default to 0):
- 274 : SP1_LOW
- 275 : SP1_HIGH
- 300 : ENC_COUNTS
- 780 : SDI_MODE
- 1038: SDI_STATE
"""

from pyModbusTCP.server import ModbusServer, DataBank
from time import sleep

HOST = "0.0.0.0"
PORT = 5020  # non-privileged

def main():
    server = ModbusServer(host=HOST, port=PORT, no_block=True)

    try:
        print(f"Starting Modbus server on {HOST}:{PORT} ...")
        server.start()
        print("Server is online.")

        # Optionally initialise some registers (all are 0 by default anyway)
        DataBank.set_words(274, [0])    # SP1_LOW
        DataBank.set_words(275, [0])    # SP1_HIGH
        DataBank.set_words(300, [0])    # ENC_COUNTS
        DataBank.set_words(780, [0])    # SDI_MODE
        DataBank.set_words(1038, [0])   # SDI_STATE

        # Just keep the server alive
        while True:
            sleep(1.0)

    except KeyboardInterrupt:
        print("\nShutting down server...")
        server.stop()
        print("Server is offline.")

if __name__ == "__main__":
    main()

