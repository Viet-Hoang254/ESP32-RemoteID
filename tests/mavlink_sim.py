r"""Zero-dependency MAVLink v2 flight-controller simulator for ESP32-RemoteID.

Sends HEARTBEAT, EXTENDED_SYS_STATE, SYSTEM_TIME, GPS_RAW_INT,
GLOBAL_POSITION_INT, and SCALED_PRESSURE over a USB-TTL serial port (default
COM4 @ 115200 bps, sysid=1, compid=1).

Usage (using PlatformIO's bundled Python which already has pyserial):
    & "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" tests/mavlink_sim.py --port COM4
"""

import argparse
import math
import struct
import sys
import time

try:
    import serial
except ImportError:
    sys.stderr.write(
        "ERROR: pyserial not found. Run with PlatformIO's Python:\n"
        '  & "$env:USERPROFILE\\.platformio\\penv\\Scripts\\python.exe" tests/mavlink_sim.py --port COM4\n'
    )
    sys.exit(1)


# MAVLink v2 constants (verified against .pio/libdeps/m5stick-c/c_library_v2)
MSG_HEARTBEAT = (0, 50)            # 9 bytes: <IBBBBB
MSG_SYSTEM_TIME = (2, 137)         # 12 bytes: <QI
MSG_GPS_RAW_INT = (24, 24)         # 52 bytes: <QiiiHHHHBBiIIIIH
MSG_SCALED_PRESSURE = (29, 115)    # 16 bytes: <Iffhh
MSG_GLOBAL_POSITION_INT = (33, 104)  # 28 bytes: <IiiiihhhH
MSG_EXTENDED_SYS_STATE = (245, 130)  # 2 bytes: <BB

# Default center: HCMUT (268 Ly Thuong Kiet, District 10, Ho Chi Minh City)
DEFAULT_LAT = 10.7721095
DEFAULT_LON = 106.6578910
GROUND_MSL_M = 8.0
GEOID_OFFSET_M = -1.5  # Approximate HAE = MSL + geoid offset in HCMC


def crc_accumulate(byte_val: int, crc: int) -> int:
    tmp = byte_val ^ (crc & 0xFF)
    tmp ^= (tmp << 4) & 0xFF
    return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF


def mavlink2_crc(data: bytes, crc_extra: int) -> int:
    crc = 0xFFFF
    for b in data:
        crc = crc_accumulate(b, crc)
    crc = crc_accumulate(crc_extra, crc)
    return crc


class Mavlink2Packer:
    def __init__(self, sysid: int = 1, compid: int = 1) -> None:
        self.sysid = sysid
        self.compid = compid
        self.seq = 0

    def pack(self, msg_def: tuple[int, int], payload: bytes) -> bytes:
        msgid, crc_extra = msg_def
        # MAVLink v2 trims trailing zero bytes (keep at least 1 byte for clarity).
        end = len(payload)
        while end > 1 and payload[end - 1] == 0:
            end -= 1
        trimmed = payload[:end]

        header = struct.pack(
            "<BBBBBBBBBB",
            0xFD,
            len(trimmed),
            0,  # incompat_flags
            0,  # compat_flags
            self.seq,
            self.sysid,
            self.compid,
            msgid & 0xFF,
            (msgid >> 8) & 0xFF,
            (msgid >> 16) & 0xFF,
        )
        self.seq = (self.seq + 1) & 0xFF
        crc = mavlink2_crc(header[1:] + trimmed, crc_extra)
        return header + trimmed + struct.pack("<H", crc)


def main() -> None:
    parser = argparse.ArgumentParser(description="MAVLink v2 simulator for ESP32-RemoteID")
    parser.add_argument("--port", default="COM4", help="USB-TTL COM port (default: COM4)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("--lat", type=float, default=DEFAULT_LAT, help="Center latitude (deg)")
    parser.add_argument("--lon", type=float, default=DEFAULT_LON, help="Center longitude (deg)")
    parser.add_argument("--radius", type=float, default=30.0, help="Orbit radius (m)")
    parser.add_argument("--alt", type=float, default=35.0, help="Cruise altitude AGL (m)")
    parser.add_argument("--speed", type=float, default=5.0, help="Ground speed (m/s)")
    parser.add_argument("--duration", type=float, default=0.0, help="Seconds to run (0 = forever)")
    parser.add_argument("--arm-delay", type=float, default=2.0, help="Seconds before arming (default: 2.0)")
    parser.add_argument("--show-rx", action="store_true", help="Print key ESP32 log lines received on the same port (e.g. COM3)")
    args = parser.parse_args()

    packer = Mavlink2Packer(sysid=1, compid=1)
    meters_per_deg_lat = 111132.0
    meters_per_deg_lon = 111320.0 * math.cos(math.radians(args.lat))
    omega = (args.speed / args.radius) if args.radius > 0.1 else 0.0

    print(f"Opening {args.port} @ {args.baud} bps (sysid=1, compid=1)...")
    print(f"Orbit center: ({args.lat:.7f}, {args.lon:.7f}), radius={args.radius}m, alt={args.alt}m AGL")
    print("Press Ctrl+C to stop.\n")

    t0 = time.monotonic()
    last_1hz = -10.0
    last_2hz = -10.0
    last_5hz = -10.0
    last_print = -10.0
    tx_packets = 0

    rx_buf = bytearray()
    rx_keywords = (
        "[RID AUTH]", "[RID ANTENNA]", "[RID BLE]", "[RID AGE]",
        "[RID TAKEOFF]", "[CURRENT DRONE]", "[LOCKED TAKEOFF",
        "[RID SYSTEM]", "[RID SYSTEM EVENT]",
    )

    ser = serial.Serial()
    ser.port = args.port
    ser.baudrate = args.baud
    ser.timeout = 0.02
    ser.dtr = False
    ser.rts = False
    ser.open()

    with ser:
        try:
            while True:
                now_mono = time.monotonic()
                elapsed = now_mono - t0
                if args.duration > 0 and elapsed >= args.duration:
                    break

                boot_ms = int(now_mono * 1000.0) & 0xFFFFFFFF
                unix_us = int(time.time() * 1_000_000)

                armed = elapsed >= args.arm_delay
                if not armed:
                    rel_alt = 0.0
                    north_m = 0.0
                    east_m = 0.0
                    vn = 0.0
                    ve = 0.0
                    vd = 0.0
                    hdg_deg = 0.0
                    landed_state = 1  # MAV_LANDED_STATE_ON_GROUND
                else:
                    flight_t = elapsed - args.arm_delay
                    climb_t = min(flight_t, 5.0)
                    rel_alt = args.alt * (climb_t / 5.0)
                    vd = -(args.alt / 5.0) if flight_t < 5.0 else 0.0
                    angle = omega * flight_t
                    north_m = args.radius * math.sin(angle)
                    east_m = args.radius * (1.0 - math.cos(angle))
                    vn = args.radius * omega * math.cos(angle)
                    ve = args.radius * omega * math.sin(angle)
                    hdg_deg = (math.degrees(math.atan2(ve, vn)) + 360.0) % 360.0
                    landed_state = 2  # MAV_LANDED_STATE_IN_AIR

                lat = args.lat + (north_m / meters_per_deg_lat)
                lon = args.lon + (east_m / meters_per_deg_lon)
                msl_m = GROUND_MSL_M + rel_alt
                hae_m = msl_m + GEOID_OFFSET_M
                ground_speed = math.hypot(vn, ve)

                frames = bytearray()

                if elapsed - last_5hz >= 0.2:
                    last_5hz = elapsed
                    # Send SYSTEM_TIME at 5 Hz right before GPI with the same boot_ms so
                    # RidLocationAgeMonitor never sees negative jitter (clockAmbiguous).
                    sys_time_payload = struct.pack("<QI", unix_us, boot_ms)
                    frames += packer.pack(MSG_SYSTEM_TIME, sys_time_payload)
                    tx_packets += 1

                    # GPS_RAW_INT
                    gps_payload = struct.pack(
                        "<QiiiHHHHBBiIIIIH",
                        unix_us,
                        int(round(lat * 1e7)),
                        int(round(lon * 1e7)),
                        int(round(msl_m * 1000.0)),
                        85,   # eph (HDOP 0.85)
                        110,  # epv (VDOP 1.10)
                        int(round(ground_speed * 100.0)),
                        int(round(hdg_deg * 100.0)) % 36000,
                        3,    # fix_type = 3D fix
                        14,   # satellites_visible
                        int(round(hae_m * 1000.0)),
                        1200,    # h_acc (1.2 m)
                        1800,    # v_acc (1.8 m)
                        200,     # vel_acc (0.2 m/s)
                        500000,  # hdg_acc (5.0 deg)
                        0,       # yaw (not provided)
                    )
                    frames += packer.pack(MSG_GPS_RAW_INT, gps_payload)

                    # GLOBAL_POSITION_INT
                    gpi_payload = struct.pack(
                        "<IiiiihhhH",
                        boot_ms,
                        int(round(lat * 1e7)),
                        int(round(lon * 1e7)),
                        int(round(msl_m * 1000.0)),
                        int(round(rel_alt * 1000.0)),
                        int(round(vn * 100.0)),
                        int(round(ve * 100.0)),
                        int(round(vd * 100.0)),
                        int(round(hdg_deg * 100.0)) % 36000,
                    )
                    frames += packer.pack(MSG_GLOBAL_POSITION_INT, gpi_payload)
                    tx_packets += 2

                if elapsed - last_2hz >= 0.5:
                    last_2hz = elapsed
                    # SCALED_PRESSURE (ISA barometric approx)
                    press_hpa = 1013.25 * math.pow(1.0 - (msl_m / 44330.0), 5.255)
                    press_payload = struct.pack("<Iffhh", boot_ms, press_hpa, 0.0, 2900, 0)
                    frames += packer.pack(MSG_SCALED_PRESSURE, press_payload)
                    tx_packets += 1

                if elapsed - last_1hz >= 1.0:
                    last_1hz = elapsed
                    # HEARTBEAT: custom_mode=0, type=2 (quadrotor), autopilot=3 (ardupilotmega)
                    base_mode = 0x81 if armed else 0x01
                    sys_status = 4 if armed else 3  # ACTIVE / STANDBY
                    hb_payload = struct.pack("<IBBBBB", 0, 2, 3, base_mode, sys_status, 3)
                    frames += packer.pack(MSG_HEARTBEAT, hb_payload)

                    # EXTENDED_SYS_STATE
                    ext_payload = struct.pack("<BB", 0, landed_state)
                    frames += packer.pack(MSG_EXTENDED_SYS_STATE, ext_payload)
                    tx_packets += 2

                if frames:
                    ser.write(frames)

                if args.show_rx and ser.in_waiting > 0:
                    rx_buf += ser.read(ser.in_waiting)
                    while b"\n" in rx_buf:
                        raw_line, rx_buf = rx_buf.split(b"\n", 1)
                        line = raw_line.decode("utf-8", "replace").rstrip("\r")
                        if any(k in line for k in rx_keywords):
                            print(f"  ESP32> {line}")

                if elapsed - last_print >= 1.0:
                    last_print = elapsed
                    state_str = "ARMED/AIR" if armed else "DISARMED"
                    print(
                        f"[{elapsed:6.1f}s] {state_str:9s} lat={lat:.7f} lon={lon:.7f} "
                        f"alt={rel_alt:4.1f}m spd={ground_speed:3.1f}m/s hdg={hdg_deg:5.1f}deg pkts={tx_packets}"
                    )

                time.sleep(0.02)
        except KeyboardInterrupt:
            print("\nStopped by user.")

    print(f"Done. Total MAVLink v2 packets sent: {tx_packets}")


if __name__ == "__main__":
    main()
