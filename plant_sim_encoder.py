#!/usr/bin/env python3
"""
Plant simulator for the solar dish system using pyModbusTCP.

This matches the register map used by:
  - testSolarDish.py (controller)
  - asda_sim_server.py (Modbus server)

Registers:
  274 : SP1_LOW    (low word of 32-bit signed speed setpoint, 0.1 rpm units)
  275 : SP1_HIGH   (high word)
  300 : ENC_COUNTS (16-bit encoder counts, 0..65535)
  500 : HOME_SW    (virtual home switch: 1 when dish near HOME_AZ_DEG)
  501 : LIM_NEG_SW (virtual west/negative limit: 1 when beyond AZ_MIN_DEG)
  502 : LIM_POS_SW (virtual east/positive limit: 1 when beyond AZ_MAX_DEG)

We simulate:
  - A simple first-order motor speed response to rpm_cmd
  - Integrate rpm to encoder counts

Encoder counts are then read by testSolarDish.py and converted to dish angle.
"""

from pyModbusTCP.client import ModbusClient
import time

# ----------------------------------------------------------------------
# Modbus config (must match asda_sim_server.py + testSolarDish.py)
# ----------------------------------------------------------------------
MODBUS_HOST = "127.0.0.1"
MODBUS_PORT = 5020
UNIT_ID     = 1   # for clarity

# Controller / server register map
REG_SP1_LOW   = 274   # low word of 32-bit signed SP1
REG_SP1_HIGH  = 275   # high word
REG_ENC_COUNT = 300   # encoder counts
REG_HOME_SW   = 500
REG_LIM_NEG   = 501
REG_LIM_POS   = 502

# ----------------------------------------------------------------------
# Motor and encoder model
# ----------------------------------------------------------------------
SPEED_SCALE        = 10.0       # 0.1 rpm units
ENC_COUNTS_PER_REV = 10000.0
DT                 = 0.05       # simulation timestep [s]
MOTOR_TAU          = 0.4        # first-order time constant [s]
MAX_16             = 0xFFFF
GEAR_RATIO_TOTAL   = 30800.0    # motor rev / dish rev

# Virtual switch geometry (deg)
HOME_AZ_DEG        = 180.0
AZ_MIN_DEG         = 63.93
AZ_MAX_DEG         = 296.08
SWITCH_TOL_DEG     = 0.1


# ----------------------------------------------------------------------
# Helpers
# ----------------------------------------------------------------------
def connect_client():
    client = ModbusClient(host=MODBUS_HOST,
                          port=MODBUS_PORT,
                          unit_id=UNIT_ID,
                          auto_open=True,
                          auto_close=False)
    if not client.open():
        raise RuntimeError(f"Could not connect to Modbus server {MODBUS_HOST}:{MODBUS_PORT}")
    return client


def read_speed_command(client):
    """
    Read 32-bit signed speed command in 0.1 rpm units from regs 274/275.

    testSolarDish.py writes:
        low  = val & 0xFFFF
        high = (val >> 16) & 0xFFFF
        write_multiple_registers(274, [low, high])

    So the 32-bit value is:
        raw32 = (high << 16) | low
    """
    regs = client.read_holding_registers(REG_SP1_LOW, 2)
    if not regs:
        return 0.0

    low, high = regs
    raw32 = (high << 16) | low

    # signed 32-bit
    if raw32 & 0x80000000:
        raw32 -= 0x100000000

    rpm_cmd = raw32 / SPEED_SCALE
    return rpm_cmd


def read_encoder(client):
    regs = client.read_holding_registers(REG_ENC_COUNT, 1)
    if not regs:
        return 0
    return regs[0]


def write_encoder(client, value):
    client.write_single_register(REG_ENC_COUNT, int(value) & MAX_16)


def write_switches(client, home, lim_neg, lim_pos):
    client.write_single_register(REG_HOME_SW, 1 if home else 0)
    client.write_single_register(REG_LIM_NEG, 1 if lim_neg else 0)
    client.write_single_register(REG_LIM_POS, 1 if lim_pos else 0)


# ----------------------------------------------------------------------
# Main plant loop
# ----------------------------------------------------------------------
def main():
    client = connect_client()
    print("[PLANT] Connected to Modbus server.")

    # Start at home position to avoid instant limit trips
    motor_rpm = 0.0
    motor_revs_total = (HOME_AZ_DEG / 360.0) * GEAR_RATIO_TOTAL
    enc = (motor_revs_total * ENC_COUNTS_PER_REV) % 65536
    write_encoder(client, enc)
    write_switches(client, True, False, False)
    last_print = 0.0

    try:
        while True:
            t0 = time.time()

            # 1) Read speed command from controller
            rpm_cmd = read_speed_command(client)

            # 2) Simple first-order motor speed response
            alpha = DT / (MOTOR_TAU + DT)
            motor_rpm += alpha * (rpm_cmd - motor_rpm)

            # 3) Integrate to encoder counts
            rev_per_sec = motor_rpm / 60.0
            motor_revs_total += rev_per_sec * DT
            enc = (enc + rev_per_sec * DT * ENC_COUNTS_PER_REV) % 65536

            # 4) Write encoder back
            write_encoder(client, enc)

            # 4b) Virtual switches based on dish angle
            dish_deg = (motor_revs_total / GEAR_RATIO_TOTAL) * 360.0
            home_sw = abs(dish_deg - HOME_AZ_DEG) <= SWITCH_TOL_DEG
            lim_neg = dish_deg <= AZ_MIN_DEG
            lim_pos = dish_deg >= AZ_MAX_DEG

            # Block motion further into a limit; allow moving away
            if lim_neg and rpm_cmd < 0:
                motor_rpm = min(motor_rpm, 0.0)
            if lim_pos and rpm_cmd > 0:
                motor_rpm = max(motor_rpm, 0.0)

            write_switches(client, home_sw, lim_neg, lim_pos)

            # 5) Debug print once per second
            now = time.time()
            if now - last_print > 1.0:
                print(f"[PLANT] rpm_cmd={rpm_cmd:7.2f}, "
                      f"rpm_act={motor_rpm:7.2f}, enc={int(enc):6d}, "
                      f"dish={dish_deg:8.2f} deg, home={int(home_sw)}, "
                      f"lim_neg={int(lim_neg)}, lim_pos={int(lim_pos)}")
                last_print = now

            # Keep loop timing
            elapsed = time.time() - t0
            if elapsed < DT:
                time.sleep(DT - elapsed)

    except KeyboardInterrupt:
        print("\n[PLANT] Stopped.")
    finally:
        client.close()


if __name__ == "__main__":
    main()
