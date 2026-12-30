import http.client
import math
import re
import socket
import struct
import time

from esp_connection import connect_to_esp

# COMMAND PROTOCOL

SYNC_1 = 0xA5
SYNC_2 = 0x5A
PROTOCOL_VERSION = 1

MSG_SET_MODE = 0x10
MSG_SET_ARM_STATE = 0x11
MSG_OPEN_LOOP_ROTOR = 0x20
MSG_OPEN_LOOP_SERVO = 0x21
MSG_OPEN_LOOP_ALL = 0x22
MSG_CLOSED_LOOP_1_SETPOINT = 0x30
MSG_SET_THRUST_SCALE = 0x31

MESSAGE_NAMES = {
    MSG_SET_MODE: "SET_MODE",
    MSG_SET_ARM_STATE: "SET_ARM_STATE",
    MSG_OPEN_LOOP_ROTOR: "OPEN_LOOP_ROTOR",
    MSG_OPEN_LOOP_SERVO: "OPEN_LOOP_SERVO",
    MSG_OPEN_LOOP_ALL: "OPEN_LOOP_ALL",
    MSG_CLOSED_LOOP_1_SETPOINT: "CLOSED_LOOP_1_SETPOINT",
    MSG_SET_THRUST_SCALE: "SET_THRUST_SCALE",
}

MODE_STANDBY = 0
MODE_OPEN_LOOP = 1
MODE_CLOSED_LOOP_1 = 2
MODE_CLOSED_LOOP_2 = 3

MODE_NAMES = {
    MODE_STANDBY: "STANDBY",
    MODE_OPEN_LOOP: "OPEN LOOP",
    MODE_CLOSED_LOOP_1: "CLOSED LOOP 1",
    MODE_CLOSED_LOOP_2: "CLOSED LOOP 2",
}

TCP_ACK_ACCEPTED = 0x06
TCP_ACK_REJECTED = 0x15

ACK_TIMEOUT = 10.0

# AUTOMATIC CLOSED-LOOP TEST -- FANUC REGISTER SYNCHRONIZATION
# R[90] selects setpoint index R[90] - 1 directly
# Cyclic sequences need no reset to zero; missed polls do not shift the mapping
AUTO_SETPOINTS_DEG = [
    (0.0, 0.0, 0.0),

    # Example trajectory setpoints:
    # (5.0, 0.0, 0.0),
    # (-5.0, 0.0, 0.0),
    # (0.0, 5.0, 0.0),
    # (0.0, -5.0, 0.0),
]

# Leave FANUC_IP empty to prompt for the address in AUTO mode
FANUC_IP = ""
FANUC_SYNC_REGISTER = 90
FANUC_HTTP_TIMEOUT = 2.0
FANUC_STATUS_PERIOD = 1.0

# CRC-16 / CCITT-FALSE

def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF

    for byte in data:
        crc ^= byte << 8

        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF

    return crc

# FRAME GENERATION

def build_frame(message_type: int, sequence: int, payload: bytes) -> bytes:
    body = struct.pack("<BBIH", PROTOCOL_VERSION, message_type, sequence, len(payload),) + payload

    crc = crc16_ccitt_false(body)

    return (bytes([SYNC_1, SYNC_2]) + body + struct.pack("<H", crc))

# COMMAND CLIENT

class CommandClient:
    def __init__(self):
        self.sock = None
        self.ip = None
        self.port = None
        self.sequence = 0

    def close(self):
        if self.sock is None:
            return

        try:
            self.sock.shutdown(2)
        except OSError:
            pass

        try:
            self.sock.close()
        except OSError:
            pass

        self.sock = None

    def connect(self):
        self.close()

        self.sock, self.ip, self.port = connect_to_esp("command")

    def send_command(self, message_type: int, payload: bytes):
        sequence = self.sequence
        frame = build_frame(message_type, sequence, payload)

        while True:
            if self.sock is None:
                self.connect()

            try:
                self.sock.sendall(frame)
                accepted = self.wait_for_ack()

                break

            except OSError as error:
                print()
                print(f"Command connection lost: {error}")
                print("Rediscovering immediately...")
                self.close()

        name = MESSAGE_NAMES.get(message_type, f"0x{message_type:02X}",)

        print()
        if accepted:
            print(f"{name}" f" | seq={sequence}" f" | {len(frame)} bytes" f" | ACCEPTED")
        else:
            print(f"{name}" f" | seq={sequence}" f" | {len(frame)} bytes" f" | REJECTED")
        print("Frame:", frame.hex(" "))

        self.sequence = (self.sequence + 1) & 0xFFFFFFFF
        return accepted

    def set_mode(self, mode: int):
        if mode not in MODE_NAMES:
            raise ValueError("Invalid operating mode.")

        accepted = self.send_command(MSG_SET_MODE, struct.pack("<B", mode),)

        print(f"Requested mode: {MODE_NAMES[mode]}")
        return accepted

    def set_arm_state(self, armed: bool):
        accepted = self.send_command(MSG_SET_ARM_STATE, struct.pack("<B", 1 if armed else 0),)

        print("Requested state: ARMED" if armed else "Requested state: DISARMED")
        return accepted

    def set_rotor(self, rotor: int, percent: float):
        if rotor not in (1, 2, 3):
            raise ValueError("Rotor must be 1, 2 or 3.")

        if not math.isfinite(percent):
            raise ValueError("Throttle must be finite.")

        if not 0.0 <= percent <= 100.0:
            raise ValueError("Throttle must be between 0 and 100%.")

        rotor_index = rotor - 1

        self.send_command(MSG_OPEN_LOOP_ROTOR, struct.pack("<Bf", rotor_index, percent),)

        print(f"Rotor {rotor}: {percent:.2f}%")

    def set_servo(self, angle_rad: float):
        if not math.isfinite(angle_rad):
            raise ValueError("Servo angle must be finite.")

        self.send_command(MSG_OPEN_LOOP_SERVO, struct.pack("<f", angle_rad),)

        print(f"Servo command: {angle_rad:.4f} rad")

    def set_all(self, rotor1: float, rotor2: float, rotor3: float, servo_angle: float,):
        rotor_values = (rotor1, rotor2, rotor3)

        for value in rotor_values:
            if not math.isfinite(value):
                raise ValueError("Rotor command must be finite.")

            if not 0.0 <= value <= 100.0:
                raise ValueError("Rotor commands must be between 0 and 100%.")

        if not math.isfinite(servo_angle):
            raise ValueError("Servo angle must be finite.")

        self.send_command(MSG_OPEN_LOOP_ALL, struct.pack("<ffff", rotor1, rotor2, rotor3, servo_angle,),)

        print(f"Rotor 1: {rotor1:.2f}%")
        print(f"Rotor 2: {rotor2:.2f}%")
        print(f"Rotor 3: {rotor3:.2f}%")
        print(f"Servo:   {servo_angle:.4f} rad")

    def wait_for_ack(self):
        self.sock.settimeout(ACK_TIMEOUT)

        try:
            response = self.sock.recv(1)

        except socket.timeout:
            raise TimeoutError("No ACK received from STM.")

        finally:
            self.sock.settimeout(None)

        if not response:
            raise ConnectionError("Command connection closed.")

        value = response[0]

        if value == TCP_ACK_ACCEPTED:
            return True

        if value == TCP_ACK_REJECTED:
            return False

        raise RuntimeError(f"Unexpected ACK byte: 0x{value:02X}")

    def send_closed_loop_1_setpoint(self, roll_rad: float, pitch_rad: float, yaw_rad: float,):
        values = (roll_rad, pitch_rad, yaw_rad)

        if not all(math.isfinite(value) for value in values):
            raise ValueError("Attitude setpoint values must be finite.")

        payload = struct.pack("<fff", roll_rad, pitch_rad, yaw_rad,)

        return self.send_command(MSG_CLOSED_LOOP_1_SETPOINT, payload,)

    def set_thrust_scale(self, scale: float):
        if not math.isfinite(scale):
            raise ValueError("Thrust scale must be finite.")

        if not 0.0 <= scale <= 1.0:
            raise ValueError("Thrust scale must be between 0.0 and 1.0.")

        self.send_command(MSG_SET_THRUST_SCALE, struct.pack("<f", scale),)

        print(f"Requested thrust scale: " f"{scale:.4f} ({100.0 * scale:.2f}%)")

# INPUT HELPERS

def read_float(prompt: str) -> float:
    while True:
        try:
            value = float(input(prompt))

            if not math.isfinite(value):
                raise ValueError

            return value

        except ValueError:
            print("Invalid number.")

def read_int(prompt: str) -> int:
    while True:
        try:
            return int(input(prompt))
        except ValueError:
            print("Invalid integer.")

# FANUC HTTP / AUTOMATIC TEST HELPERS

def format_setpoint_deg(setpoint):
    return (f"roll={setpoint[0]:.2f} deg, " f"pitch={setpoint[1]:.2f} deg, " f"yaw={setpoint[2]:.2f} deg")

def send_auto_setpoint(client, index):
    roll_deg, pitch_deg, yaw_deg = AUTO_SETPOINTS_DEG[index]

    accepted = client.send_closed_loop_1_setpoint(math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg),)

    if not accepted:
        raise RuntimeError("STM rejected CLOSED_LOOP_1_SETPOINT while automatic test was running.")

    print(f"AUTO setpoint {index + 1}/{len(AUTO_SETPOINTS_DEG)}: " f"{format_setpoint_deg(AUTO_SETPOINTS_DEG[index])}")

def build_fanuc_register_pattern(register_number):
    # Accept both [90] = 3 and R[90] = 3
    return re.compile(rf"(?:R)?\[\s*{register_number}\s*\]\s*=\s*([-+]?\d+(?:\.\d+)?)", re.IGNORECASE,)

def read_fanuc_register(fanuc_ip, register_number):
    """
    Read one FANUC numeric register from /MD/NUMREG.VA.

    Returns:
        (value, request_time_seconds)
    """
    pattern = build_fanuc_register_pattern(register_number)
    t0 = time.perf_counter()

    conn = http.client.HTTPConnection(fanuc_ip, timeout=FANUC_HTTP_TIMEOUT,)

    try:
        conn.request("GET", "/MD/NUMREG.VA", headers={"Connection": "close", "Cache-Control": "no-cache",},)

        response = conn.getresponse()
        raw = response.read()

        if response.status != 200:
            raise RuntimeError(f"FANUC HTTP returned status {response.status}.")

    finally:
        conn.close()

    request_time = time.perf_counter() - t0
    text = raw.decode("ascii", errors="ignore")
    match = pattern.search(text)

    if match is None:
        raise RuntimeError(f"R[{register_number}] was not found in NUMREG.VA.")

    value_float = float(match.group(1))

    # Use the register as an integer setpoint ID
    value_int = int(round(value_float))
    if abs(value_float - value_int) > 1e-6:
        raise RuntimeError(f"R[{register_number}] must contain an integer, got {value_float}.")

    return value_int, request_time

def resolve_fanuc_ip():
    if FANUC_IP.strip():
        return FANUC_IP.strip()

    while True:
        value = input("FANUC IP address: ").strip()
        if value:
            return value
        print("IP address cannot be empty.")

def run_automatic_setpoint_sequence(client):
    if not AUTO_SETPOINTS_DEG:
        print("AUTO_SETPOINTS_DEG is empty.")
        return

    fanuc_ip = resolve_fanuc_ip()

    print()
    print("=" * 64)
    print("AUTOMATIC CLOSED LOOP 1 -- FANUC R[] SYNCHRONIZATION")
    print("=" * 64)
    print(f"FANUC: http://{fanuc_ip}/MD/NUMREG.VA")
    print(f"Sync register: R[{FANUC_SYNC_REGISTER}]")
    print()

    for index, setpoint in enumerate(AUTO_SETPOINTS_DEG, start=1):
        print(f"R[{FANUC_SYNC_REGISTER}]={index:<3} -> " f"{format_setpoint_deg(setpoint)}")

    print()
    print("The FANUC register selects the setpoint directly; it is not a NEXT pulse.")
    print("No reset-to-zero is required between trajectory loops. " "Only changes of R[] are processed.")
    print("HTTP is polled continuously at the maximum rate allowed by the controller.")
    print("Ctrl+C stops AUTO mode and attempts to DISARM immediately.")
    print()

    # Verify FANUC communication before changing STM state
    print("Checking FANUC web server...")
    initial_register, initial_request_time = read_fanuc_register(fanuc_ip, FANUC_SYNC_REGISTER,)
    print(f"FANUC ready: R[{FANUC_SYNC_REGISTER}]={initial_register}, " f"HTTP {initial_request_time * 1000.0:.1f} ms")

    confirmation = input('Type "ARM" to start automatic test: ')
    if confirmation != "ARM":
        print("Automatic test cancelled.")
        return

    armed_by_auto = False

    try:
        print()
        print("Selecting CLOSED LOOP 1...")
        if not client.set_mode(MODE_CLOSED_LOOP_1):
            raise RuntimeError("STM rejected CLOSED LOOP 1 mode. Is the tricopter already armed?")

        # Load the first setpoint before arming
        current_index = 0
        send_auto_setpoint(client, current_index)

        print()
        print("Arming...")
        if not client.set_arm_state(True):
            raise RuntimeError("STM rejected ARM command.")

        armed_by_auto = True

        # Capture the current register as baseline; process subsequent changes only
        last_register, baseline_request_time = read_fanuc_register(fanuc_ip, FANUC_SYNC_REGISTER,)
        last_status_time = 0.0
        http_samples = 0
        http_time_sum = 0.0

        print()
        print("AUTO TEST ACTIVE")
        print(f"Baseline: R[{FANUC_SYNC_REGISTER}]={last_register} " f"(HTTP {baseline_request_time * 1000.0:.1f} ms).")
        print(f"Waiting for changes of R[{FANUC_SYNC_REGISTER}].")
        print("Start the FANUC trajectory now. Ctrl+C aborts and disarms.")

        while True:
            register_value, request_time = read_fanuc_register(fanuc_ip, FANUC_SYNC_REGISTER,)

            http_samples += 1
            http_time_sum += request_time
            now = time.monotonic()

            if register_value != last_register:
                old_value = last_register
                last_register = register_value

                print()
                print(f"FANUC EVENT: R[{FANUC_SYNC_REGISTER}] " f"{old_value} -> {register_value} " f"| HTTP {request_time * 1000.0:.1f} ms")

                if not 1 <= register_value <= len(AUTO_SETPOINTS_DEG):
                    print(f"WARNING: R[{FANUC_SYNC_REGISTER}]={register_value} " f"has no matching AUTO_SETPOINTS_DEG row. Ignored.")
                    continue

                requested_index = register_value - 1

                if requested_index == current_index:
                    print(f"Setpoint {register_value} is already active; " "no duplicate command sent.")
                    continue

                send_auto_setpoint(client, requested_index)
                current_index = requested_index

            if now - last_status_time >= FANUC_STATUS_PERIOD:
                avg_ms = (http_time_sum / http_samples * 1000.0 if http_samples else 0.0)
                print("\r" f"R[{FANUC_SYNC_REGISTER}]={register_value:<4} " f"HTTP={request_time * 1000.0:6.1f} ms " f"avg={avg_ms:6.1f} ms " f"active SP={current_index + 1:<3}    ", end="", flush=True,)
                last_status_time = now

    except KeyboardInterrupt:
        print()
        print("Automatic test interrupted by user.")

    except Exception as error:
        print()
        print(f"Automatic test aborted: {error}")

    finally:
        if armed_by_auto:
            print()
            print("AUTO safety disarm...")

            try:
                client.set_arm_state(False)
            except Exception as error:
                print(f"WARNING: automatic DISARM command failed: {error}")

        print("Automatic test stopped.")

# MENU

def print_menu():
    print()
    print("=" * 52)
    print("TRICOPTER COMMAND CONSOLE")
    print("=" * 52)
    print("m  - set operating mode")
    print("a  - ARM")
    print("d  - DISARM")
    print("r  - control one rotor")
    print("s  - control servo")
    print("x  - control all actuators")
    print("p  - set CLOSED LOOP 1 attitude setpoint")
    print("t  - set thrust scale")
    print("u  - automatic CLOSED LOOP 1 synchronized from FANUC R[90]")
    print("h  - show menu")
    print("q  - quit")
    print("=" * 52)

# MAIN

def main():
    client = CommandClient()

    try:
        client.connect()
        print_menu()

        while True:
            command = input("\nCommand > ").strip().lower()

            if command == "m":
                print()
                print("0 - STANDBY")
                print("1 - OPEN LOOP")
                print("2 - CLOSED LOOP 1")
                print("3 - CLOSED LOOP 2")

                mode = read_int("Mode: ")

                try:
                    client.set_mode(mode)
                except ValueError as error:
                    print(error)

            elif command == "a":
                print()
                confirmation = input('Type "ARM" to confirm: ')

                if confirmation != "ARM":
                    print("Arm cancelled.")
                    continue

                client.set_arm_state(True)

            elif command == "d":
                client.set_arm_state(False)

            elif command == "r":
                print()
                rotor = read_int("Rotor [1-3]: ")
                percent = read_float("Throttle [%]: ")

                try:
                    client.set_rotor(rotor, percent)
                except ValueError as error:
                    print(error)

            elif command == "s":
                print()
                angle = read_float("Servo angle [rad]: ")

                try:
                    client.set_servo(angle)
                except ValueError as error:
                    print(error)

            elif command == "x":
                print()
                r1 = read_float("Rotor 1 [%]: ")
                r2 = read_float("Rotor 2 [%]: ")
                r3 = read_float("Rotor 3 [%]: ")
                servo = read_float("Servo [rad]: ")

                try:
                    client.set_all(r1, r2, r3, servo)
                except ValueError as error:
                    print(error)

            elif command == "p":
                print()
                print("CLOSED LOOP 1 attitude setpoint")
                print("Enter angles in degrees; they are sent to STM in radians.")

                roll_deg = read_float("Roll [deg]: ")
                pitch_deg = read_float("Pitch [deg]: ")
                yaw_deg = read_float("Yaw [deg]: ")

                try:
                    client.send_closed_loop_1_setpoint(math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg),)
                except ValueError as error:
                    print(error)

            elif command == "t":
                print()
                print("THRUST SCALE")
                print("0% = no thrust, 100% = full calculated thrust.")

                scale_percent = read_float("Thrust scale [%]: ")

                if not 0.0 <= scale_percent <= 100.0:
                    print("Thrust scale must be between 0 and 100%.")
                    continue

                try:
                    client.set_thrust_scale(scale_percent / 100.0)
                except ValueError as error:
                    print(error)

            elif command == "u":
                run_automatic_setpoint_sequence(client)

            elif command == "h":
                print_menu()

            elif command == "q":
                print("Closing command console.")
                break

            elif command == "":
                continue

            else:
                print("Unknown command. Press 'h' for help.")

    except KeyboardInterrupt:
        print()
        print("Interrupted by user.")

    finally:
        client.close()

if __name__ == "__main__":
    main()
