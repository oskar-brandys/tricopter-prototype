import json
import math
import shutil
import socket
import sys
import time

LOCAL_TELEMETRY_HOST = "127.0.0.1"
LOCAL_TELEMETRY_PORT = 6003
LOCAL_TELEMETRY_REQUEST = b"GET_LATEST_TELEMETRY_V1"

REFRESH_PERIOD = 0.10
REQUEST_TIMEOUT = 0.25
STALE_THRESHOLD_MS = 500.0

# One- or two-column layout
TWO_COLUMN_MIN_WIDTH = 74
COLUMN_GAP = 3

GROUPS = [
    (
        "SENSORS",
        [
            ("acc_x_meas", "m/s^2"),
            ("acc_y_meas", "m/s^2"),
            ("acc_z_meas", "m/s^2"),
            ("gyro_x_meas", "rad/s"),
            ("gyro_y_meas", "rad/s"),
            ("gyro_z_meas", "rad/s"),
            ("mag_x_meas", "uT"),
            ("mag_y_meas", "uT"),
            ("mag_z_meas", "uT"),
            ("baro_pressure_meas", "Pa"),
            ("rotor_1_speed_meas", "RPM"),
            ("rotor_2_speed_meas", "RPM"),
            ("rotor_3_speed_meas", "RPM"),
            ("battery_voltage", "V"),
            ("esc_current", "A"),
        ],
    ),
    (
        "ESTIMATOR",
        [
            ("pos_x_est", "m"),
            ("pos_y_est", "m"),
            ("pos_z_est", "m"),
            ("roll_est", "rad"),
            ("pitch_est", "rad"),
            ("yaw_est", "rad"),
            ("vel_x_est", "m/s"),
            ("vel_y_est", "m/s"),
            ("vel_z_est", "m/s"),
            ("p_est", "rad/s"),
            ("q_est", "rad/s"),
            ("r_est", "rad/s"),
        ],
    ),
    (
        "CONTROL / COMMANDS",
        [
            ("servo_angle_cmd", "rad"),
            ("rotor_1_speed_cmd", "%"),
            ("rotor_2_speed_cmd", "%"),
            ("rotor_3_speed_cmd", "%"),
        ],
    ),
    (
        "CONTROLLER",
        [
            ("fc_mode", ""),
            ("fc_P_pos", ""),
            ("fc_D_pos", ""),
            ("fc_P_att", ""),
            ("fc_D_att", ""),
        ],
    ),
]

def format_value(value):
    if value is None:
        return "---"

    if isinstance(value, float):
        if not math.isfinite(value):
            return str(value)

        magnitude = abs(value)

        if magnitude == 0.0:
            return "0.000"
        if magnitude >= 100000.0:
            return f"{value:.3e}"
        if magnitude >= 1000.0:
            return f"{value:.1f}"
        if magnitude >= 100.0:
            return f"{value:.2f}"
        if magnitude >= 10.0:
            return f"{value:.3f}"
        if magnitude >= 1.0:
            return f"{value:.4f}"
        if magnitude >= 0.01:
            return f"{value:.5f}"

        return f"{value:.2e}"

    return str(value)

def field_line(name, unit, data, width):
    value = format_value(data.get(name))
    right = f"{value} {unit}" if unit else value

    # Drop units first when space is limited
    name_width = width - len(right) - 1
    if name_width < 1 and unit:
        right = value
        name_width = width - len(right) - 1

    if name_width < 1:
        return (name + " " + right)[:width]

    if len(name) > name_width:
        shown_name = name[: max(1, name_width - 1)] + ("~" if name_width >= 2 else "")
    else:
        shown_name = name

    return f"{shown_name:<{name_width}} {right}"[:width]

def split_for_two_columns(fields):
    # Split vertically to keep related fields together
    midpoint = (len(fields) + 1) // 2
    return fields[:midpoint], fields[midpoint:]

def append_group(lines, title, fields, data, width, columns):
    lines.append(f"[{title}]")

    if columns == 1:
        for name, unit in fields:
            lines.append(field_line(name, unit, data, width))
        return

    left_fields, right_fields = split_for_two_columns(fields)

    gap = " " * COLUMN_GAP
    left_width = (width - COLUMN_GAP) // 2
    right_width = width - COLUMN_GAP - left_width

    for row in range(max(len(left_fields), len(right_fields))):
        if row < len(left_fields):
            left = field_line(*left_fields[row], data, left_width)
        else:
            left = ""

        if row < len(right_fields):
            right = field_line(*right_fields[row], data, right_width)
        else:
            right = ""

        lines.append(left.ljust(left_width) + gap + right)

def append_wrapped_status(lines, items, width):
    current = ""

    for item in items:
        if not current:
            current = item
            continue

        candidate = current + " | " + item
        if len(candidate) <= width:
            current = candidate
        else:
            lines.append(current[:width])
            current = item

    if current:
        lines.append(current[:width])

def render_frame(snapshot):
    terminal = shutil.get_terminal_size(fallback=(120, 30))

    # Reserve one character to prevent terminal wrapping
    width = max(32, terminal.columns - 1)
    columns = 2 if width >= TWO_COLUMN_MIN_WIDTH else 1

    connected = snapshot.get("connected", False)
    age_ms = snapshot.get("age_ms")
    data = snapshot.get("data", {})
    stats = snapshot.get("stats", {})

    if age_ms is None:
        freshness = "NO DATA"
    elif age_ms > STALE_THRESHOLD_MS:
        freshness = f"STALE {age_ms:.0f} ms"
    else:
        freshness = f"LIVE {age_ms:.0f} ms"

    lines = ["TRICOPTER LIVE TELEMETRY"]

    append_wrapped_status(lines, ["link=" + ("CONNECTED" if connected else "DISCONNECTED"), freshness, f"packet={snapshot.get('packet_number', '---')}", f"sample={snapshot.get('sample_index', '---')}/{snapshot.get('sample_count', '---')}", f"t={snapshot.get('packet_timestamp_us', '---')}us", f"mask={snapshot.get('field_mask', '---')}",], width,)

    append_wrapped_status(lines, [f"packets={stats.get('packets', 0)}", f"samples={stats.get('samples', 0)}", f"missing={stats.get('packet_gaps', 0)}", f"CRC={stats.get('crc_errors', 0)}", f"format={stats.get('format_errors', 0)}",], width,)

    lines.append("-" * min(width, 80))

    shown = set()

    for title, fields in GROUPS:
        append_group(lines, title, fields, data, width, columns)
        shown.update(name for name, _ in fields)

    extra_fields = [(name, "") for name in data if name not in shown]
    if extra_fields:
        append_group(lines, "OTHER", extra_fields, data, width, columns)

    # Prevent terminal wrapping
    return "\n".join(line[:width] for line in lines)

def render_unavailable(message):
    terminal = shutil.get_terminal_size(fallback=(120, 30))
    width = max(32, terminal.columns - 1)

    lines = [
        "TRICOPTER LIVE TELEMETRY",
        "receive.py telemetry API unavailable.",
        message,
        f"Waiting for localhost UDP {LOCAL_TELEMETRY_HOST}:{LOCAL_TELEMETRY_PORT} ...",
        "Ctrl+C to stop.",
    ]

    return "\n".join(line[:width] for line in lines)

class TerminalRenderer:
    def __init__(self):
        self.last_size = None
        self.last_line_count = 0

    def draw(self, frame):
        size = shutil.get_terminal_size(fallback=(120, 30))
        current_size = (size.columns, size.lines)

        # Clear the terminal after resizing to avoid reflow artifacts
        if current_size != self.last_size:
            sys.stdout.write("\033[2J\033[H")
            self.last_size = current_size
            self.last_line_count = 0
        else:
            sys.stdout.write("\033[H")

        new_lines = frame.splitlines()
        display_lines = list(new_lines)

        # Clear leftover rows
        if len(display_lines) < self.last_line_count:
            display_lines.extend([""] * (self.last_line_count - len(display_lines)))

        # Clear rows before redrawing shorter values
        for index, line in enumerate(display_lines):
            if index:
                sys.stdout.write("\n")
            sys.stdout.write("\033[2K")
            sys.stdout.write(line)

        sys.stdout.write("\033[J")
        sys.stdout.flush()

        self.last_line_count = len(new_lines)

def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(REQUEST_TIMEOUT)

    renderer = TerminalRenderer()

    sys.stdout.write("\033[2J\033[H\033[?25l")
    sys.stdout.flush()

    try:
        while True:
            cycle_start = time.monotonic()

            try:
                sock.sendto(LOCAL_TELEMETRY_REQUEST, (LOCAL_TELEMETRY_HOST, LOCAL_TELEMETRY_PORT),)

                reply, _ = sock.recvfrom(65535)
                snapshot = json.loads(reply.decode("utf-8"))
                renderer.draw(render_frame(snapshot))

            except socket.timeout:
                renderer.draw(render_unavailable("No reply from receive.py."))

            except (OSError, UnicodeDecodeError, json.JSONDecodeError) as error:
                renderer.draw(render_unavailable(f"Local telemetry error: {error}"))

            remaining = REFRESH_PERIOD - (time.monotonic() - cycle_start)
            if remaining > 0.0:
                time.sleep(remaining)

    except KeyboardInterrupt:
        pass

    finally:
        sock.close()
        sys.stdout.write("\033[?25h\n")
        sys.stdout.flush()

if __name__ == "__main__":
    main()
