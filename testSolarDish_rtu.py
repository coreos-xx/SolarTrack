#!/usr/bin/env python3
"""
Solar dish azimuth tracker using pymodbus RTU and ASDA-like registers.

Features:
  - Computes current solar azimuth and azimuth rate (LAT/LON/ELEV via Astropy).
  - Feedforward: sun az rate -> motor rpm (gear ratio).
  - Feedback: dish angle from encoder counts (P0-09 at 0x0012), integrating motor revs.
  - Speed command SP1 at regs 0x0112/0x0113 (0.1 rpm, signed 32-bit).
  - CLI:
      * --parked-at <deg> : sets home/initial angle (clamped to yearly/default az range)
      * --slew-to         : on startup, auto-slew to current sun az then track

Keyboard controls (if TTY):
  - s : toggle motor drive ON/OFF (writes SDI_STATE)
  - a : jog CCW (momentary, holds for JOG_HOLD_SEC window)
  - d : jog CW
  - '+' : double jog speed (up to 256x)
  - '-' : halve jog speed (min 1x)
  - h : home to south switch (zeros dish at HOME_AZ_DEG; clears limit trips)
  - g : after homing, slew to current sun az then track

Logic:
  - At startup:
      * Optionally scan ~every STEP_DAYS_MIN_ΜΑΧ days over current year to get yearly min/max az (or use defaults)
      * Home angle set from --parked-at, else today’s sunrise az, else yearly min
      * If --slew-to: drive ON, slew to current sun az, then TRACK
  - Every loop:
      * Compute today’s sunrise/sunset + az, and next day sunrise az (for night slew)
      * Classify phase: NIGHT_BEFORE / DAY_TRACK / NIGHT_AFTER
      * Modes (drive ON):
          - SLEW_* : fast slew to sun or next sunrise (uses SLEW_LOOP_DT)
          - JOG    : if jog keys active
          - TRACK  : feedforward + P correction (uses TRACK_LOOP_DT)
      * Night: slew to next sunrise az; drive OFF or NIGHT_* holds rpm=0
"""

import time
import sys
import select
import termios
import tty
import numpy as np
from datetime import datetime, timedelta, date, timezone 
import argparse

# Transport: RTU (real drive via USB-RS485).
try:
    from pymodbus.client import ModbusSerialClient
except Exception:
    ModbusSerialClient = None

from astropy.time import Time
from astropy.coordinates import EarthLocation, AltAz, get_sun
import astropy.units as u
from astropy.utils import iers

# Prevent Astropy from hanging while trying to download IERS tables when offline.
iers.conf.auto_download = False
iers.conf.auto_max_age = None
iers.conf.use_builtin_iers = True


# ----------------------------------------------------------------------
# Site & mechanics
# ----------------------------------------------------------------------
#Exact site location: 24.29558793164319, 54.4461543344047
LAT = 24.29558793164319 #25.2
LON = 54.4461543344047  #55.3
ELEV = 0.0


GEAR_RATIO_TOTAL   = 30800.0   # motor rev / dish rev
ENC_COUNTS_PER_REV = 10000.0   # encoder counts per motor rev

K_SPEED        = GEAR_RATIO_TOTAL / (360.0 * 60.0)  # rpm per (deg/hour)
TRACK_RPM_MAX  = 200.0
SLEW_RPM_MAX   = 2500.0
KP_POS         = 1   # rpm per degree

# Direction configuration
# MOTOR_DIR sets how commanded rpm maps to physical motion. Flip to -1.0 if positive command moves the dish the wrong way.
# ENCODER_DIR flips the sign of integrated counts; keep 1.0 unless your encoder counts are reversed.
MOTOR_DIR      = 1.0   # multiplies commanded rpm before sending to drive
ENCODER_DIR    = 1.0   # multiplies encoder delta when integrating angle

# Base jog speed in rpm (before multiplier)
JOG_BASE_RPM   = 30.0   # ~tracking speed in your logs

# Slew tolerance (deg) for considering a target reached
SLEW_TOL_DEG   = 0.05

# Main loop timing (s). Use faster loop during slews to avoid encoder wrap.
TRACK_LOOP_DT  = 1
SLEW_LOOP_DT   = 0.01
LOOP_DT_MIN    = 0.005   # absolute floor to avoid starving the loop

# Tracking window offsets (hours): delay tracking start after sunrise, stop before sunset; used for day window and night parking target
SUNRISE_OFFSET_HOURS = 0.0
SUNSET_OFFSET_HOURS  = 0.0

# Limit encoder delta per controller iteration so wrap math stays correct
ENCODER_DELTA_LIMIT = 20000.0

# Homing settings
HOME_AZ_DEG    = 180.0   # physical home (south) switch position
HOMING_RPM     = SLEW_RPM_MAX

# Jog hold window (s): if no 'a'/'d' within this time, jog stops
JOG_HOLD_SEC   = 0.2

DEBUG_TIME_OFFSET_HOURS = 0.0
STEP_DAYS_MIN_ΜΑΧ = 10  # days between samples when scanning yearly az range

# Azimuth scan control: toggle yearly scan or use fixed defaults
USE_YEARLY_SCAN = False
DEFAULT_AZ_MIN = 63.93
DEFAULT_AZ_MAX = 296.08
# ----------------------------------------------------------------------
# Modbus settings (RTU)
# Drive register map is direct from Delta ASDA-A2; comments note required drive params.
# ----------------------------------------------------------------------

UNIT_ID = 1

# Real drive Modbus map (RTU)
DRIVE_REG_SP1_LOW   = 0x0112
DRIVE_REG_SP1_HIGH  = 0x0113
DRIVE_REG_ENC_COUNT = (0x0012, 0x0013)  # P0-09 CM1 low/high; set P0-17=3 for encoder pulses
DRIVE_REG_SDI_MODE  = 0x030C  # P3-06 SDI communication control source select
DRIVE_REG_SDI_STATE = 0x040E  # P4-07 ITST software DI state (bit0=SON, bit2=SPD0, bit3=SPD1, etc.)
DRIVE_REG_HOME_SW   = (0x040E, 0)  # P4-07 ITST bit0 = DI1 = HOME
DRIVE_REG_LIM_NEG   = (0x040E, 1)  # P4-07 ITST bit1 = DI2 = NEG LIMIT
DRIVE_REG_LIM_POS   = (0x040E, 2)  # P4-07 ITST bit2 = DI3 = POS LIMIT


# ----------------------------------------------------------------------
# Keyboard helpers (non-blocking single-key read on Linux)
# ----------------------------------------------------------------------

def setup_keyboard():
    """Put terminal into cbreak mode so we can read single keys without Enter."""
    fd = sys.stdin.fileno()
    orig = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    return orig


def restore_keyboard(orig):
    """Restore original terminal settings."""
    fd = sys.stdin.fileno()
    termios.tcsetattr(fd, termios.TCSADRAIN, orig)


def get_key_nonblocking():
    """Return a single key if available, otherwise None."""
    if not sys.stdin.isatty():
        return None
    r, _, _ = select.select([sys.stdin], [], [], 0)
    if r:
        ch = sys.stdin.read(1)
        return ch
    return None


# ----------------------------------------------------------------------
# Solar helpers
# ----------------------------------------------------------------------

def earth_location():
    return EarthLocation(lat=LAT * u.deg, lon=LON * u.deg, height=ELEV * u.m)


def sun_alt_az(times_utc, lat, lon, elev):
    loc = EarthLocation(lat=lat * u.deg, lon=lon * u.deg, height=elev * u.m)
    altaz_frame = AltAz(obstime=times_utc, location=loc)
    sun_altaz = get_sun(times_utc).transform_to(altaz_frame)
    return sun_altaz.alt.deg, sun_altaz.az.deg


def sun_alt_only(time_utc):
    alt_deg, _ = sun_alt_az(time_utc, LAT, LON, ELEV)
    return alt_deg


def current_az_rate_and_angle_deg():
    now = now_utc_astropy()
    dt_s = 20.0

    t1 = now - (dt_s / 2.0) * u.s
    t2 = now + (dt_s / 2.0) * u.s

    _, az1 = sun_alt_az(t1, LAT, LON, ELEV)
    _, az2 = sun_alt_az(t2, LAT, LON, ELEV)
    _, az_now = sun_alt_az(now, LAT, LON, ELEV)

    az_rad = np.unwrap(np.deg2rad([az1, az_now, az2]))
    az_deg = np.rad2deg(az_rad)
    az1_u, az_now_u, az2_u = az_deg

    dAz = az2_u - az1_u
    dt_h = dt_s / 3600.0
    dadt = dAz / dt_h

    return az_now_u, dadt


def find_daily_sunrise_sunset(d_utc):
    """
    Approximate sunrise/sunset for a given UTC date d_utc (datetime.date).

    Returns:
        sunrise_time (astropy Time or None),
        sunset_time  (astropy Time or None),
        sunrise_az   (float or None),
        sunset_az    (float or None)
    """
    # We work in UTC for simplicity; for Dubai this is okay
    # midnight to midnight+1 day
    t0 = Time(datetime(d_utc.year, d_utc.month, d_utc.day, 0, 0, 0, tzinfo=timezone.utc))
    t1 = t0 + 1.0 * u.day

    # coarse scan each 10 minutes
    n_steps = int(24 * 60 / 10) + 1
    times = t0 + np.linspace(0, 24, n_steps) * u.hour
    alts = []
    for t in times:
        alts.append(sun_alt_only(t))
    alts = np.array(alts)

    # sign changes for sunrise (alt: - → +) and sunset (+ → -)
    sunrise_idx = None
    sunset_idx = None
    for i in range(len(alts) - 1):
        if alts[i] < 0 <= alts[i + 1]:
            sunrise_idx = i
            break
    for i in range(len(alts) - 1):
        if alts[i] > 0 >= alts[i + 1]:
            sunset_idx = i
            break

    # refine with bisection around the sign-change intervals
    def refine_event(i, target_rising=True):
        if i is None:
            return None, None
        t_a = times[i]
        t_b = times[i + 1]
        alt_a = alts[i]
        alt_b = alts[i + 1]

        # If no sign change, just return midpoint
        if alt_a * alt_b > 0:
            # midpoint in time: t_a + (t_b - t_a)/2
            t_mid = t_a + (t_b - t_a) / 2
            _, az_mid = sun_alt_az(t_mid, LAT, LON, ELEV)
            return t_mid, float(az_mid)

        for _ in range(15):
            t_mid = t_a + (t_b - t_a) / 2
            alt_mid = sun_alt_only(t_mid)
            if alt_a * alt_mid <= 0:
                t_b, alt_b = t_mid, alt_mid
            else:
                t_a, alt_a = t_mid, alt_mid

        t_mid = t_a + (t_b - t_a) / 2
        _, az_mid = sun_alt_az(t_mid, LAT, LON, ELEV)
        return t_mid, float(az_mid)
    sunrise_time, sunrise_az = refine_event(sunrise_idx, True)
    sunset_time, sunset_az   = refine_event(sunset_idx, False)

    return sunrise_time, sunset_time, sunrise_az, sunset_az


def compute_yearly_az_range(year=None, step_days=10):
    """
    Scan over the year and estimate min sunrise azimuth and max sunset azimuth.
    Uses only astropy and the current LAT/LON/ELEV.
    """
    if year is None:
        year = datetime.utcnow().year

    d_start = date(year, 1, 1)
    d_end   = date(year, 12, 31)

    az_sunrise_list = []
    az_sunset_list  = []

    d = d_start
    scan_count = 0
    print(f"[INIT] Scanning azimuth range for year {year} (step {step_days} days)...", flush=True)
    while d <= d_end:
        sr, ss, az_sr, az_ss = find_daily_sunrise_sunset(d)
        if az_sr is not None:
            az_sunrise_list.append(az_sr)
        if az_ss is not None:
            az_sunset_list.append(az_ss)
        d += timedelta(days=step_days)
        scan_count += 1
        if scan_count % 10 == 0:
            print(f"[INIT]  ...processed {scan_count} samples", flush=True)

    if len(az_sunrise_list) == 0 or len(az_sunset_list) == 0:
        # fallback: full 0..360 if something fails
        return 0.0, 360.0

    az_min = float(min(az_sunrise_list))
    az_max = float(max(az_sunset_list))
    return az_min, az_max

def now_utc_datetime():
    """Return timezone-aware datetime in UTC with debug offset applied."""
    base = datetime.now(timezone.utc)
    return base + timedelta(hours=DEBUG_TIME_OFFSET_HOURS)


def now_utc_astropy():
    """Return astropy Time in UTC with debug offset applied."""
    return Time(now_utc_datetime())


# ----------------------------------------------------------------------
# Mechanics
# ----------------------------------------------------------------------

def dish_rate_to_motor_rpm(dadt_deg_per_hour):
    return K_SPEED * dadt_deg_per_hour


def saturate_rpm(rpm, limit=TRACK_RPM_MAX):
    return max(-limit, min(limit, rpm))


def compute_safe_loop_dt(base_dt, rpm_cmd):
    """Keep encoder deltas below ENCODER_DELTA_LIMIT counts per update."""
    rpm_abs = abs(rpm_cmd)
    if rpm_abs < 1e-6:
        return max(base_dt, LOOP_DT_MIN)

    counts_per_sec = (rpm_abs / 60.0) * ENC_COUNTS_PER_REV
    if counts_per_sec < 1e-6:
        return max(base_dt, LOOP_DT_MIN)

    dt_limit = ENCODER_DELTA_LIMIT / counts_per_sec
    dt_limit = max(dt_limit, LOOP_DT_MIN)
    return max(LOOP_DT_MIN, min(base_dt, dt_limit))


def slew_direction_from_error(error_deg, tolerance=SLEW_TOL_DEG):
    """Return -1/0/+1 depending on which way we need to slew to reduce error."""
    if abs(error_deg) < tolerance:
        return 0
    return -1 if error_deg < 0 else 1


# ----------------------------------------------------------------------
# Modbus helpers (pyModbusTCP)
# ----------------------------------------------------------------------

def init_client(args):
    if not args.rtu_port:
        raise RuntimeError("RTU port is required (e.g. --rtu-port /dev/ttyUSB0)")
    if ModbusSerialClient is None:
        raise RuntimeError("pymodbus is required for RTU mode (pip install pymodbus)")
    client = ModbusSerialClient(
        port=args.rtu_port,
        baudrate=args.baudrate,
        parity=args.parity,
        stopbits=args.stopbits,
        bytesize=8,
        timeout=1,
    )
    if not client.connect():
        raise RuntimeError(f"Could not open RTU port {args.rtu_port}")
    return client


def servo_on(client, reg_mode, reg_state):
    # Write some "servo on" flags
    client.write_register(reg_mode, 0x0001, unit=UNIT_ID)
    client.write_register(reg_state, 0x0001, unit=UNIT_ID)


def servo_off(client, reg_state):
    client.write_register(reg_state, 0x0000, unit=UNIT_ID)


def write_sp1_rpm(client, reg_low, reg_high, rpm: float):
    rpm = max(min(rpm, 6000.0), -6000.0)
    val = int(round(rpm * 10.0))  # 0.1 rpm units (signed 32-bit)

    if val < 0:
        val = (1 << 32) + val

    low  = val & 0xFFFF
    high = (val >> 16) & 0xFFFF

    client.write_registers(reg_low, [low, high], unit=UNIT_ID)


def read_encoder_counts(client, reg_enc):
    if isinstance(reg_enc, tuple):
        # 32-bit: low/high contiguous
        resp = client.read_holding_registers(reg_enc[0], 2, unit=UNIT_ID)
        if not resp or not hasattr(resp, "registers") or len(resp.registers) < 2:
            return None
        low, high = resp.registers[:2]
        return (high << 16) | low
    resp = client.read_holding_registers(reg_enc, 1, unit=UNIT_ID)
    if not resp or not hasattr(resp, "registers"):
        return None
    return resp.registers[0]


def read_switches(client, reg_home, reg_lim_neg, reg_lim_pos):
    if reg_home is None:
        return False, False, False

    # Bitfield mode (tuple of (address, bit) for DI mapping via ITST)
    if isinstance(reg_home, tuple):
        addr, bit_home = reg_home
        bit_lim_neg = reg_lim_neg[1] if isinstance(reg_lim_neg, tuple) else None
        bit_lim_pos = reg_lim_pos[1] if isinstance(reg_lim_pos, tuple) else None
        resp = client.read_holding_registers(addr, 1, unit=UNIT_ID)
        regs = resp.registers if resp and hasattr(resp, "registers") else None
        if not regs:
            return False, False, False
        val = regs[0]
        def bit_on(bit):
            return bool(val & (1 << bit)) if bit is not None else False
        return bit_on(bit_home), bit_on(bit_lim_neg), bit_on(bit_lim_pos)

    # Legacy contiguous-register mode (simulator path)
    resp = client.read_holding_registers(reg_home, 3, unit=UNIT_ID)
    if not resp or not hasattr(resp, "registers") or len(resp.registers) < 3:
        return False, False, False
    home_sw, lim_neg, lim_pos = resp.registers
    return bool(home_sw), bool(lim_neg), bool(lim_pos)


# ----------------------------------------------------------------------
# Main loop
# ----------------------------------------------------------------------

def main(args):
    client = init_client(args)

    # RTU register map
    reg_sp1_low, reg_sp1_high = DRIVE_REG_SP1_LOW, DRIVE_REG_SP1_HIGH
    reg_enc = DRIVE_REG_ENC_COUNT
    reg_mode, reg_state = DRIVE_REG_SDI_MODE, DRIVE_REG_SDI_STATE
    reg_home, reg_lim_neg, reg_lim_pos = (
        DRIVE_REG_HOME_SW if DRIVE_REG_HOME_SW else None,
        DRIVE_REG_LIM_NEG if DRIVE_REG_LIM_NEG else None,
        DRIVE_REG_LIM_POS if DRIVE_REG_LIM_POS else None,
    )

    # Force DI1/2/3 to use hardware terminals (P3-06 bits0-2 = 0) unless disabled.
    if args.set_p3_06_terminal:
        client.write_register(DRIVE_REG_SDI_MODE, 0x0000, unit=UNIT_ID)

    # ---- yearly azimuth range for this LAT/LON/ELEV ----
    if USE_YEARLY_SCAN:
        year = datetime.now(timezone.utc).year
        AZ_MIN_YEAR, AZ_MAX_YEAR = compute_yearly_az_range(year=year, step_days=STEP_DAYS_MIN_ΜΑΧ)
        print(f"Year {year} azimuth range: sunrise_min={AZ_MIN_YEAR:.2f} deg, "
              f"sunset_max={AZ_MAX_YEAR:.2f} deg")
    else:
        AZ_MIN_YEAR, AZ_MAX_YEAR = DEFAULT_AZ_MIN, DEFAULT_AZ_MAX
        print(f"Using default azimuth range: sunrise_min={AZ_MIN_YEAR:.2f} deg, "
              f"sunset_max={AZ_MAX_YEAR:.2f} deg")

    # Handle parked-at argument (clamp to allowed range)
    if args.parked_at is None:
        parked_at_target = AZ_MIN_YEAR
    else:
        parked_raw = args.parked_at
        parked_at_target = np.clip(parked_raw, AZ_MIN_YEAR, AZ_MAX_YEAR)
        if parked_at_target != parked_raw:
            print(f"parked-at clamped to [{AZ_MIN_YEAR:.2f}, {AZ_MAX_YEAR:.2f}] -> {parked_at_target:.2f} deg")
    print(f"Parked-at target: {parked_at_target:.2f} deg")

    # Use today's sunrise azimuth as home if available, else fall back to yearly min
    today_utc = now_utc_datetime()
    today_date = date(today_utc.year, today_utc.month, today_utc.day)
    sr_init, ss_init, az_sr_init, az_ss_init = find_daily_sunrise_sunset(today_date)
    if args.parked_at is not None:
        dish_zero_deg = parked_at_target
        print(f"Home set from parked-at: {dish_zero_deg:.2f} deg")
    elif az_sr_init is not None:
        dish_zero_deg = az_sr_init
        print(f"Home set to today's sunrise azimuth: {dish_zero_deg:.2f} deg")
    else:
        dish_zero_deg = AZ_MIN_YEAR
        print(f"Home defaulted to yearly min sunrise azimuth: {dish_zero_deg:.2f} deg")

    # Start with motor OFF unless slew requested; enable drive if slewing
    drive_enabled = bool(args.slew_to)
    if drive_enabled:
        servo_on(client, reg_mode, reg_state)
        print("Drive auto-enabled for slew startup.")
    else:
        servo_off(client, reg_state)

    # integrate motor revolutions from encoder counts (32-bit from drive)
    last_counts = None    # last raw value
    motor_revs  = 0.0     # accumulated motor revolutions

    # Jog state
    jog_multiplier = 1.0
    last_jog_dir = 0      # -1 CCW, +1 CW
    last_jog_key_time = 0.0

    # Homing / manual slew state
    homing_active = False
    manual_slew_target = None
    g_request = False
    limit_tripped = False
    limit_backoff_dir = 0
    home_latched = False
    home_sw = False
    lim_neg = False
    lim_pos = False

    # per-day sunrise/sunset cache (initialized for today)
    cached_day = today_date
    sr_next = None
    sunrise_today = sr_init
    sunset_today  = ss_init
    az_sunrise_today = az_sr_init
    az_sunset_today  = az_ss_init
    az_sunrise_adj_today = None
    az_next_sunrise_today = None
    az_next_sunrise_adj = None
    startup_state = "SLEW_TO_SUN" if args.slew_to else "READY"

    # Set up keyboard (if possible)
    orig_termios = None
    try:
        if sys.stdin.isatty():
            orig_termios = setup_keyboard()
            print("Keyboard: s=drive ON/OFF, a=CCW, d=CW, '+/-'=jog speed, h=home, g=slew to sun")
        else:
            print("No TTY on stdin; keyboard control disabled.")
    except Exception as e:
        print(f"Keyboard control disabled: {e}")
        orig_termios = None

    try:
        while True:
            loop_time = time.time()

            # ----------------------------------------------------------
            # Keyboard handling (flush all pending keys)
            # ----------------------------------------------------------
            key = get_key_nonblocking()
            while key is not None:
                now_t = loop_time

                if key == 's':
                    # Toggle drive enable
                    drive_enabled = not drive_enabled
                    if drive_enabled:
                        servo_on(client, reg_mode, reg_state)
                    else:
                        servo_off(client, reg_state)

                elif key == 'a':
                    # Momentary CCW jog
                    last_jog_dir = -1
                    last_jog_key_time = now_t

                elif key == 'd':
                    # Momentary CW jog
                    last_jog_dir = 1
                    last_jog_key_time = now_t

                elif key == '+':
                    jog_multiplier = min(jog_multiplier * 2.0, 256.0)
                elif key == '-':
                    jog_multiplier = max(jog_multiplier / 2.0, 1.0)

                elif key == 'h':
                    # Start homing toward south switch
                    homing_active = True
                    manual_slew_target = None
                    g_request = False
                    startup_state = "READY"
                    limit_tripped = False
                    drive_enabled = True
                    servo_on(client)

                elif key == 'g':
                    # Request slew to sun after homing
                    g_request = True

                elif key == 'c':
                    # Cancel: clear slews/tracking flags and limits, stop drive
                    homing_active = False
                    manual_slew_target = None
                    g_request = False
                    startup_state = "READY"
                    limit_tripped = False
                    limit_backoff_dir = 0
                    drive_enabled = False
                    servo_off(client, reg_state)
                    last_jog_dir = 0
                    jog_multiplier = 1.0
                    print("Cancel: stopped drive, cleared slews/limits.", flush=True)

                # Read next key (if repeat has queued more)
                key = get_key_nonblocking()

            # Decide effective jog_dir based on recent keypress
            now_t = loop_time
            if now_t - last_jog_key_time < JOG_HOLD_SEC:
                jog_dir = last_jog_dir
            else:
                jog_dir = 0

            # ----------------------------------------------------------
            # Solar reference (clipped to yearly az range)
            # ----------------------------------------------------------
            az_ref_raw, dadt = current_az_rate_and_angle_deg()
            # clip to yearly azimuth range
            az_ref = np.clip(az_ref_raw, AZ_MIN_YEAR, AZ_MAX_YEAR)
            rpm_ideal = dish_rate_to_motor_rpm(dadt)  # sun horizontal speed converted to motor rpm
            rpm_ff = rpm_ideal

            # ----------------------------------------------------------
            # Encoder / dish angle (integrated from counts)
            # ----------------------------------------------------------
            counts = read_encoder_counts(client, reg_enc)
            if counts is None:
                print("Encoder read error")
                time.sleep(1.0)
                continue

            enc_bits = 32 if isinstance(reg_enc, tuple) else 16
            mask = (1 << enc_bits) - 1
            counts_mod = counts & mask

            if last_counts is None:
                last_counts = counts_mod
            else:
                half_range = (1 << (enc_bits - 1))
                full_range = (1 << enc_bits)
                delta_counts = ENCODER_DIR * ((counts_mod - last_counts + half_range) % full_range - half_range)
                motor_revs += delta_counts / ENC_COUNTS_PER_REV
                last_counts = counts_mod

            # Offset dish angle so that "home" is the min yearly sunrise azimuth
            dish_deg = dish_zero_deg + (motor_revs / GEAR_RATIO_TOTAL) * 360.0

            # Position error & correction (always defined, used in DAY_TRACK)
            err = az_ref - dish_deg
            rpm_corr = KP_POS * err

            # Read virtual switches (home/limits)
            home_sw, lim_neg, lim_pos = read_switches(client, reg_home, reg_lim_neg, reg_lim_pos)
            if home_sw and not home_latched:
                motor_revs = 0.0
                last_counts = counts_mod
                dish_zero_deg = HOME_AZ_DEG
                home_latched = True
                print("Home switch seen: re-zeroed to HOME_AZ_DEG", flush=True)
            elif not home_sw:
                home_latched = False

            # ----------------------------------------------------------
            # Daily sunrise/sunset for current day
            # ----------------------------------------------------------
            utc_now = now_utc_datetime()
            day_today = date(utc_now.year, utc_now.month, utc_now.day)

            if cached_day != day_today:
                # recompute for new day
                sr, ss, az_sr, az_ss = find_daily_sunrise_sunset(day_today)
                sr_next, _, az_sr_next, _ = find_daily_sunrise_sunset(day_today + timedelta(days=1))
                sunrise_today = sr
                sunset_today  = ss
                az_sunrise_today = az_sr
                az_sunset_today  = az_ss
                az_sunrise_adj_today = None
                az_next_sunrise_today = az_sr_next
                az_next_sunrise_adj = None
                cached_day = day_today
                print(f"New day: sunrise ~ {sr.iso} az={az_sr:.2f} deg, "
                      f"sunset ~ {ss.iso} az={az_ss:.2f} deg, "
                      f"next sunrise az={az_sr_next if az_sr_next is not None else float('nan'):.2f}")

            # Apply user offsets to sunrise/sunset times
            sunrise_adj = sunrise_today + timedelta(hours=SUNRISE_OFFSET_HOURS) if sunrise_today else None
            sunset_adj = sunset_today - timedelta(hours=SUNSET_OFFSET_HOURS) if sunset_today else None
            if sunrise_adj:
                _, az_adj = sun_alt_az(sunrise_adj, LAT, LON, ELEV)
                az_sunrise_adj_today = az_adj
            if sr_next:
                sr_next_adj = sr_next + timedelta(hours=SUNRISE_OFFSET_HOURS)
                _, az_next_adj = sun_alt_az(sr_next_adj, LAT, LON, ELEV)
                az_next_sunrise_adj = az_next_adj

            # classify day phase (UTC based)
            t_now_ast = now_utc_astropy()
            if sunrise_today is None or sunset_today is None:
                day_phase = "UNKNOWN"
            else:
                if sunrise_adj and t_now_ast < sunrise_adj:
                    day_phase = "NIGHT_BEFORE"
                elif sunset_adj and t_now_ast > sunset_adj:
                    day_phase = "NIGHT_AFTER"
                else:
                    day_phase = "DAY_TRACK"

            # If requested and homed, start tracking only during adjusted day window; otherwise wait
            if g_request and abs(dish_deg - HOME_AZ_DEG) <= SLEW_TOL_DEG:
                if day_phase == "DAY_TRACK":
                    manual_slew_target = az_ref
                    homing_active = False
                    g_request = False
                    drive_enabled = True
                    servo_on(client, reg_mode, reg_state)
                else:
                    # stay parked until adjusted sunrise window opens
                    manual_slew_target = None

            # Limit stop/backoff
            limit_active = dish_deg <= AZ_MIN_YEAR or dish_deg >= AZ_MAX_YEAR or lim_neg or lim_pos
            if limit_active and not limit_tripped:
                print(f"HARD LIMIT: dish {dish_deg:.2f} outside [{AZ_MIN_YEAR:.2f}, {AZ_MAX_YEAR:.2f}] "
                      f"or switch hit (neg={lim_neg}, pos={lim_pos})")
                limit_tripped = True
                # Choose backoff direction away from the asserted limit/bound
                if lim_neg:
                    limit_backoff_dir = 1
                elif lim_pos:
                    limit_backoff_dir = -1
                elif dish_deg <= AZ_MIN_YEAR:
                    limit_backoff_dir = 1
                elif dish_deg >= AZ_MAX_YEAR:
                    limit_backoff_dir = -1
                else:
                    limit_backoff_dir = 0
                drive_enabled = True
                servo_on(client, reg_mode, reg_state)
            elif limit_tripped and not limit_active:
                print("Hard limit cleared; stopping drive.")
                limit_tripped = False
                limit_backoff_dir = 0
                drive_enabled = False
                servo_off(client, reg_state)

            # ----------------------------------------------------------
            # Mode selection and rpm command
            # ----------------------------------------------------------
            slew_dir = 0
            if limit_tripped:
                jog_rpm = limit_backoff_dir * JOG_BASE_RPM
                rpm_cmd = saturate_rpm(jog_rpm, TRACK_RPM_MAX)
                mode = "LIMIT_BACKOFF" if limit_backoff_dir != 0 else "LIMIT_HOLD"
            elif not drive_enabled:
                jog_rpm = 0.0
                rpm_cmd = 0.0
                mode = "OFF"
            elif homing_active:
                err_home = HOME_AZ_DEG - dish_deg
                slew_dir = slew_direction_from_error(err_home)
                rpm_cmd = slew_dir * HOMING_RPM
                jog_rpm = 0.0
                mode = "HOMING"
                if home_sw:
                    # Snap encoder integration to home
                    motor_revs = 0.0
                    last_counts = counts_mod
                    dish_zero_deg = HOME_AZ_DEG
                    homing_active = False
                    manual_slew_target = None
                    limit_tripped = False
                    print("Homed: dish zero set to HOME_AZ_DEG", flush=True)
                elif slew_dir == 0:
                    # Hold until switch seen
                    rpm_cmd = 0.0
            elif manual_slew_target is not None:
                err_manual = manual_slew_target - dish_deg
                slew_dir = slew_direction_from_error(err_manual)
                rpm_cmd = slew_dir * SLEW_RPM_MAX
                jog_rpm = 0.0
                mode = "MANUAL_SLEW"
                if slew_dir == 0:
                    manual_slew_target = None
                    startup_state = "READY"
                    print("Manual slew reached target; entering tracking", flush=True)
            else:
                if startup_state != "READY":
                    if day_phase == "DAY_TRACK":
                        # Startup slew: go straight to current sun az from wherever we are
                        target_az = az_ref
                        err_start = target_az - dish_deg
                        slew_dir = slew_direction_from_error(err_start)
                        rpm_cmd = slew_dir * SLEW_RPM_MAX
                        jog_rpm = 0.0
                        mode = startup_state
                        if slew_dir == 0:
                            startup_state = "READY"
                            print("Reached sun position; entering tracking", flush=True)
                    else:
                        rpm_cmd = 0.0
                        jog_rpm = 0.0
                        mode = "WAIT_DAY"
                elif day_phase == "DAY_TRACK":
                    if jog_dir != 0:
                        # JOG mode has priority
                        jog_rpm = jog_dir * jog_multiplier * JOG_BASE_RPM
                        rpm_cmd = saturate_rpm(jog_rpm, TRACK_RPM_MAX)
                        mode = "JOG"
                    else:
                        # TRACK mode (no jog, drive ON, daytime)
                        jog_rpm = 0.0
                        rpm_cmd = saturate_rpm(rpm_ff + rpm_corr, TRACK_RPM_MAX)
                        mode = "TRACK"
                elif day_phase == "NIGHT_AFTER":
                    # After sunset: hold at adjusted sunrise azimuth for next day
                    target_az = (
                        az_next_sunrise_adj if az_next_sunrise_adj is not None
                        else az_next_sunrise_today if az_next_sunrise_today is not None
                        else az_sunrise_adj_today if az_sunrise_adj_today is not None
                        else az_sunrise_today
                    )
                    if target_az is None:
                        jog_rpm = 0.0
                        rpm_cmd = 0.0
                        mode = "NIGHT_AFTER"
                    else:
                        err_night = target_az - dish_deg
                        slew_dir = slew_direction_from_error(err_night)
                        rpm_cmd = slew_dir * SLEW_RPM_MAX
                        jog_rpm = 0.0
                        mode = "SLEW_NIGHT"
                        if slew_dir == 0:
                            rpm_cmd = 0.0
                            mode = "HOLD_NIGHT"
                else:
                    # NIGHT_BEFORE or unknown -> hold
                    jog_rpm = 0.0
                    rpm_cmd = 0.0
                    mode = day_phase

            write_sp1_rpm(client, reg_sp1_low, reg_sp1_high, rpm_cmd * MOTOR_DIR)

            # Status strings
            jog_dir_str = "CCW" if jog_dir == -1 else "CW" if jog_dir == 1 else "OFF"
            drive_str   = "ON" if drive_enabled else "OFF"
            slew_dir_str = "CCW" if slew_dir == -1 else "CW" if slew_dir == 1 else "HOLD"
            homing_str = "ON" if homing_active else "OFF"
            manual_slew_str = f"{manual_slew_target:.2f}" if manual_slew_target is not None else "NONE"
            limit_str = "TRIPPED" if limit_tripped else "OK"
            home_str = "1" if home_sw else "0"
            limn_str = "1" if lim_neg else "0"
            limp_str = "1" if lim_pos else "0"

            print(
                f"Az_ref = {az_ref:8.2f} deg (raw {az_ref_raw:8.2f}), "
                f"Dish = {dish_deg:8.2f} deg, "
                f"err = {err:7.4f} deg | "
                f"dAz/dt = {dadt:7.2f} deg/h -> "
                f"rpm_ff = {rpm_ff:6.2f}, "
                f"rpm_corr = {rpm_corr:6.2f}, "
                f"rpm_ideal = {rpm_ideal:6.2f}, "
                f"rpm_cmd = {rpm_cmd:6.2f} | "
                f"mode={mode}, day_phase={day_phase}, drive={drive_str}, "
                f"slew_dir={slew_dir_str}, "
                f"jog_dir={jog_dir_str}, "
                f"homing={homing_str}, manual_target={manual_slew_str}, limits={limit_str}, "
                f"home_sw={home_str}, lim_neg={limn_str}, lim_pos={limp_str}, "
                f"jog_mult={jog_multiplier:.1f}x, "
                f"jog_rpm={jog_rpm:5.1f}"
            )

            # Adaptive loop timing: fast during slews, slower during tracking/hold
            base_dt = SLEW_LOOP_DT if mode.startswith("SLEW") else TRACK_LOOP_DT
            target_dt = compute_safe_loop_dt(base_dt, rpm_cmd)
            elapsed = time.time() - loop_time
            if elapsed < target_dt:
                time.sleep(target_dt - elapsed)

    except KeyboardInterrupt:
        print("Stopping controller...")
    finally:
        if orig_termios is not None:
            try:
                restore_keyboard(orig_termios)
            except Exception:
                pass
        # Ensure motor is off
        servo_off(client, reg_state)
        client.close()


if __name__ == "__main__":
    def parse_bool(val):
        if val is None:
            return True
        s = str(val).strip().lower()
        if s in ("1", "true", "yes", "y", "on"):
            return True
        if s in ("0", "false", "no", "n", "off"):
            return False
        raise argparse.ArgumentTypeError("Expected boolean (true/false)")

    def parse_args():
        parser = argparse.ArgumentParser(description="Solar dish azimuth tracker")
        parser.add_argument("--parked-at", type=float,
                            help="Desired parked azimuth (deg). Clamped to [min_sunrise, max_sunset].")
        parser.add_argument("-s", "--slew-to", "-slew-to",
                            nargs="?", const=True, default=False, type=parse_bool,
                            dest="slew_to",
                            help="On startup: slew to parked-at, then to sun, then start tracking. "
                                 "Pass true/false to force a value, or omit value to set true.")
        parser.add_argument("--rtu-port", help="Serial port for Modbus RTU (e.g. /dev/ttyUSB0). Required.")
        parser.add_argument("--baudrate", type=int, default=115200, help="Baudrate for RTU (default 115200).")
        parser.add_argument("--parity", default="N", help="Parity for RTU (N/E/O).")
        parser.add_argument("--stopbits", type=int, default=1, help="Stop bits for RTU (default 1).")
        parser.add_argument("--set-p3-06-terminal",
                            nargs="?", const=True, default=True, type=parse_bool,
                            help="If true (default), write P3-06 (0x030C)=0 to keep DI1/2/3 under hardware control.")
        return parser.parse_args()

    args = parse_args()
    main(args)
