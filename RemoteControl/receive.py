import csv
import json
import socket
import struct
import threading
import time
from datetime import datetime

from esp_connection import connect_to_esp

RECV_POLL_TIMEOUT = 0.50
TELEMETRY_IDLE_TIMEOUT = 5.0

LOCAL_TELEMETRY_HOST = "127.0.0.1"
LOCAL_TELEMETRY_PORT = 6003
LOCAL_TELEMETRY_REQUEST = b"GET_LATEST_TELEMETRY_V1"

latest_telemetry_lock = threading.Lock()
latest_telemetry = {
    "connected": False,
    "updated_monotonic": None,
    "packet_number": None,
    "packet_timestamp_us": None,
    "sample_index": None,
    "sample_count": None,
    "field_mask": None,
    "data": {},
    "stats": {
        "packets": 0,
        "samples": 0,
        "crc_errors": 0,
        "format_errors": 0,
        "packet_gaps": 0,
    },
}

def set_telemetry_connection_state(connected):
    with latest_telemetry_lock:
        latest_telemetry["connected"] = bool(connected)

def publish_latest_sample(packet, sample_index, sample, stats):
    with latest_telemetry_lock:
        latest_telemetry["connected"] = True
        latest_telemetry["updated_monotonic"] = time.monotonic()
        latest_telemetry["packet_number"] = packet["packet_number"]
        latest_telemetry["packet_timestamp_us"] = packet["timestamp_us"]
        latest_telemetry["sample_index"] = sample_index
        latest_telemetry["sample_count"] = packet["sample_count"]
        latest_telemetry["field_mask"] = f'0x{packet["field_mask"]:016X}'
        latest_telemetry["data"] = dict(sample)
        latest_telemetry["stats"] = dict(stats)

def local_telemetry_server():
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

    try:
        udp.bind((LOCAL_TELEMETRY_HOST, LOCAL_TELEMETRY_PORT))
    except OSError as error:
        print()
        print("Local telemetry API could not start on " f"{LOCAL_TELEMETRY_HOST}:{LOCAL_TELEMETRY_PORT}: {error}")
        print("CSV logging will continue, but telemetry_monitor.py " "will not be available.")
        print()
        udp.close()
        return

    while True:
        try:
            request, address = udp.recvfrom(1024)
        except OSError:
            continue

        if request != LOCAL_TELEMETRY_REQUEST:
            continue

        now = time.monotonic()

        with latest_telemetry_lock:
            snapshot = {
                "connected": latest_telemetry["connected"],
                "packet_number": latest_telemetry["packet_number"],
                "packet_timestamp_us": latest_telemetry["packet_timestamp_us"],
                "sample_index": latest_telemetry["sample_index"],
                "sample_count": latest_telemetry["sample_count"],
                "field_mask": latest_telemetry["field_mask"],
                "data": dict(latest_telemetry["data"]),
                "stats": dict(latest_telemetry["stats"]),
            }
            updated = latest_telemetry["updated_monotonic"]

        if updated is None:
            snapshot["age_ms"] = None
        else:
            snapshot["age_ms"] = max(0.0, (now - updated) * 1000.0)

        try:
            reply = json.dumps(snapshot, separators=(",", ":")).encode("utf-8")
            udp.sendto(reply, address)
        except (OSError, ValueError):
            pass

SYNC = b"\xA5\x5A"
PROTOCOL_VERSION = 1
PACKET_TYPE_STREAM = 1
HEADER_SIZE = 30
CRC_SIZE = 2
STM_TX_BUFFER_SIZE = 2048

FIELDS = [
    (0, "acc_x_meas", "f"),
    (1, "acc_y_meas", "f"),
    (2, "acc_z_meas", "f"),
    (3, "gyro_x_meas", "f"),
    (4, "gyro_y_meas", "f"),
    (5, "gyro_z_meas", "f"),
    (6, "mag_x_meas", "f"),
    (7, "mag_y_meas", "f"),
    (8, "mag_z_meas", "f"),
    (9, "baro_pressure_meas", "f"),
    (10, "rotor_1_speed_meas", "H"),
    (11, "rotor_2_speed_meas", "H"),
    (12, "rotor_3_speed_meas", "H"),
    (13, "battery_voltage", "f"),
    (14, "esc_current", "f"),
    (16, "pos_x_est", "f"),
    (17, "pos_y_est", "f"),
    (18, "pos_z_est", "f"),
    (19, "roll_est", "f"),
    (20, "pitch_est", "f"),
    (21, "yaw_est", "f"),
    (22, "vel_x_est", "f"),
    (23, "vel_y_est", "f"),
    (24, "vel_z_est", "f"),
    (25, "p_est", "f"),
    (26, "q_est", "f"),
    (27, "r_est", "f"),
    (32, "servo_angle_cmd", "f"),
    (33, "rotor_1_speed_cmd", "f"),
    (34, "rotor_2_speed_cmd", "f"),
    (35, "rotor_3_speed_cmd", "f"),
    (40, "fc_mode", "B"),
    (41, "fc_P_pos", "f"),
    (42, "fc_D_pos", "f"),
    (43, "fc_P_att", "f"),
    (44, "fc_D_att", "f"),
]

FIELD_NAMES = [field[1] for field in FIELDS]

def crc16_ccitt_false(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc

def calculate_sample_size(mask):
    size = 0
    for bit, name, data_type in FIELDS:
        if mask & (1 << bit):
            size += struct.calcsize("<" + data_type)
    return size

def decode_sample(payload, offset, mask):
    values = {}
    index = offset
    for bit, name, data_type in FIELDS:
        if not (mask & (1 << bit)):
            continue
        value = struct.unpack_from("<" + data_type, payload, index)[0]
        values[name] = value
        index += struct.calcsize("<" + data_type)
    return values

def find_packet(buffer, stats):
    while True:
        sync_position = buffer.find(SYNC)

        if sync_position < 0:
            if len(buffer) > 0 and buffer[-1] == 0xA5:
                del buffer[:-1]
            else:
                buffer.clear()
            return None

        if sync_position > 0:
            del buffer[:sync_position]

        if len(buffer) < HEADER_SIZE:
            return None

        version = buffer[2]
        packet_type = buffer[3]
        packet_number = struct.unpack_from("<I", buffer, 4)[0]
        field_mask = struct.unpack_from("<Q", buffer, 8)[0]
        sample_count = struct.unpack_from("<H", buffer, 16)[0]
        bytes_per_sample = struct.unpack_from("<H", buffer, 18)[0]
        payload_length = struct.unpack_from("<H", buffer, 20)[0]
        timestamp_us = struct.unpack_from("<Q", buffer, 22)[0]

        if version != PROTOCOL_VERSION:
            del buffer[0]
            stats["format_errors"] += 1
            continue

        if packet_type != PACKET_TYPE_STREAM:
            del buffer[0]
            stats["format_errors"] += 1
            continue

        expected_sample_size = calculate_sample_size(field_mask)

        if bytes_per_sample != expected_sample_size:
            del buffer[0]
            stats["format_errors"] += 1
            continue

        if payload_length != sample_count * bytes_per_sample:
            del buffer[0]
            stats["format_errors"] += 1
            continue

        packet_length = HEADER_SIZE + payload_length + CRC_SIZE

        if packet_length > STM_TX_BUFFER_SIZE:
            del buffer[0]
            stats["format_errors"] += 1
            continue

        if len(buffer) < packet_length:
            return None

        packet = bytes(buffer[:packet_length])
        received_crc = struct.unpack_from("<H", packet, packet_length - CRC_SIZE)[0]
        calculated_crc = crc16_ccitt_false(packet[2:-2])

        if received_crc != calculated_crc:
            stats["crc_errors"] += 1
            del buffer[0]
            continue

        del buffer[:packet_length]
        payload = packet[HEADER_SIZE:HEADER_SIZE + payload_length]

        return {"packet_number": packet_number, "field_mask": field_mask, "sample_count": sample_count, "bytes_per_sample": bytes_per_sample, "payload_length": payload_length, "timestamp_us": timestamp_us, "payload": payload,}

def main():
    filename = ("tricopter_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".csv")

    stats = {
        "packets": 0,
        "samples": 0,
        "crc_errors": 0,
        "format_errors": 0,
        "packet_gaps": 0,
    }

    rx_buffer = bytearray()
    last_packet_number = None

    api_thread = threading.Thread(target=local_telemetry_server, name="LocalTelemetryAPI", daemon=True,)
    api_thread.start()

    print("Telemetry logger")
    print("Output file:", filename)
    print("Local telemetry API:", f"{LOCAL_TELEMETRY_HOST}:{LOCAL_TELEMETRY_PORT}")
    print()

    with open(filename, "w", newline="") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(["packet_number", "packet_timestamp_us", "sample_index", "field_mask",] + FIELD_NAMES)
        csv_file.flush()

        try:
            while True:
                try:
                    sock, esp_ip, telemetry_port = connect_to_esp("telemetry")

                    with sock:
                        print()
                        rx_buffer.clear()
                        set_telemetry_connection_state(True)
                        sock.settimeout(RECV_POLL_TIMEOUT)

                        last_data_time = time.monotonic()
                        last_status_time = time.monotonic()
                        last_flush_time = time.monotonic()

                        while True:
                            try:
                                received = sock.recv(8192)
                            except socket.timeout:
                                now = time.monotonic()
                                if now - last_data_time >= TELEMETRY_IDLE_TIMEOUT:
                                    raise ConnectionError("Telemetry timed out " f"({TELEMETRY_IDLE_TIMEOUT:.1f} s without data)")
                                continue

                            if not received:
                                raise ConnectionError("ESP disconnected")

                            last_data_time = time.monotonic()
                            rx_buffer.extend(received)

                            while True:
                                packet = find_packet(rx_buffer, stats)
                                if packet is None:
                                    break

                                packet_number = packet["packet_number"]

                                if last_packet_number is not None:
                                    expected = (last_packet_number + 1) & 0xFFFFFFFF
                                    if packet_number != expected:
                                        difference = (packet_number - expected) & 0xFFFFFFFF
                                        if difference < 0x80000000:
                                            stats["packet_gaps"] += difference

                                last_packet_number = packet_number
                                payload = packet["payload"]
                                mask = packet["field_mask"]
                                sample_size = packet["bytes_per_sample"]

                                for sample_index in range(packet["sample_count"]):
                                    sample_offset = sample_index * sample_size
                                    sample = decode_sample(payload, sample_offset, mask)

                                    row = [
                                        packet_number,
                                        packet["timestamp_us"],
                                        sample_index,
                                        f"0x{mask:016X}",
                                    ]

                                    for name in FIELD_NAMES:
                                        row.append(sample.get(name, ""))

                                    writer.writerow(row)
                                    stats["samples"] += 1

                                    publish_latest_sample(packet, sample_index, sample, stats,)

                                stats["packets"] += 1

                            now = time.monotonic()

                            if now - last_flush_time >= 1.0:
                                csv_file.flush()
                                last_flush_time = now

                            if now - last_status_time >= 1.0:
                                print("Packets:", stats["packets"], "| Samples:", stats["samples"], "| Missing:", stats["packet_gaps"], "| CRC errors:", stats["crc_errors"], "| Format errors:", stats["format_errors"],)
                                last_status_time = now

                except (OSError, ConnectionError) as error:
                    set_telemetry_connection_state(False)
                    csv_file.flush()
                    rx_buffer.clear()

                    print()
                    print("Connection lost:", error)
                    print("Rediscovering immediately...")
                    print()

        except KeyboardInterrupt:
            set_telemetry_connection_state(False)
            csv_file.flush()

            print()
            print("Logging stopped.")
            print("File:", filename)
            print()
            print("Packets:", stats["packets"])
            print("Samples:", stats["samples"])
            print("Missing packets:", stats["packet_gaps"])
            print("CRC errors:", stats["crc_errors"])
            print("Format errors:", stats["format_errors"])

if __name__ == "__main__":
    main()
