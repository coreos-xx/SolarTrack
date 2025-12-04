# Solar Dish Tracker

Python utilities to simulate and drive a Delta ASDA-A2 servo for solar azimuth tracking. Two entrypoints:

- `testSolarDish.py` — TCP simulator client paired with `plant_sim_encoder.py` and `python asda_sim_server.py` .
- `testSolarDish_rtu.py` — RTU controller for a real drive (pymodbus, RS-485).

## Prereqs
- Python 3, virtualenv recommended.
- pip deps: `numpy`, `astropy`, `pyModbusTCP` (sim), `pymodbus` (RTU), `pyModbusTCP` for plant sim. Install via `pip install -r requirements.txt` if present, else pip install manually.
- Delta ASDA-A2 drive params set per code comments (P1-09/10/11, P3-06, P4-07, P0-17, etc.).

### Setup (venv + deps)
```bash
python3 -m venv venv
source venv/bin/activate
# If requirements.txt is present:
pip install -r requirements.txt
# Or install explicitly:
pip install numpy astropy pyModbusTCP pymodbus
```

## Key concepts
- Sunrise/sunset window: `SUNRISE_OFFSET_HOURS` / `SUNSET_OFFSET_HOURS` delay start/stop and set the night parking target (adjusted sunrise azimuth).
- Home/limits: DI bits read from P4-07 (RTU) or sim registers. Passing the home switch re-zeros dish angle to `HOME_AZ_DEG`.
- Limit handling: trips back off from the asserted limit direction; cancels with `c`.

## Scripts
### Simulation
1) Start plant: `python plant_sim_encoder.py` (Modbus TCP at 127.0.0.1:5020).
2) Run controller: `python testSolarDish.py --parked-at <deg> --slew-to true`.
   - Hotkeys: `s` drive toggle, `a/d` jog, `+/-` jog speed, `h` home, `g` slew to sun (waits for day window), `c` cancel.

### RTU (real drive)
Run: `python testSolarDish_rtu.py --rtu-port /dev/ttyUSB0 [--baudrate 115200 --parity N --stopbits 1]`.
- Default writes P3-06=0 to keep DI1/2/3 under terminal control; disable with `--set-p3-06-terminal false`.
- Same hotkeys as sim.

## Register map (RTU)
- SP1 speed command: 0x0112/0x0113 (P1-09, 0.1 rpm signed 32-bit).
- Encoder/position: 0x0012/0x0013 (P0-09 CM1, set P0-17=3 for encoder pulses).
- DI control select: 0x030C (P3-06).
- DI state read/force: 0x040E/0x040F (P4-07); bits 0/1/2 = home/neg/pos limit by default.

## Tips
- Ensure DI functions in the drive match your wiring (e.g., ORGP/NL/PL on DI1/2/3 with correct NO/NC).
- Set `HOME_AZ_DEG` to the physical angle of the home switch.
- For overnight parking, offsets must reflect your desired start/stop times; the controller holds at the adjusted sunrise azimuth once reached.
