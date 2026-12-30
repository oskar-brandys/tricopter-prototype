import ctypes
import ipaddress
import select
import socket
import struct
import sys
import time

DISCOVERY_PORT = 5002
DISCOVERY_REQUEST = b"TRICOPTER_DISCOVER_V1"
DISCOVERY_RESPONSE = "TRICOPTER_ESP_V1"
DISCOVERY_INTERVAL = 0.20
TCP_CONNECT_TIMEOUT = 1.00
INTERFACE_REFRESH_INTERVAL = 2.0

class _IpAddrRow(ctypes.Structure):
    _fields_ = [
        ("address", ctypes.c_uint32),
        ("index", ctypes.c_uint32),
        ("mask", ctypes.c_uint32),
        ("broadcast_flag", ctypes.c_uint32),
        ("reassembly_size", ctypes.c_uint32),
        ("unused", ctypes.c_uint16),
        ("type", ctypes.c_uint16),
    ]

class _IpAddrTable(ctypes.Structure):
    _fields_ = [("count", ctypes.c_uint32), ("rows", _IpAddrRow * 1)]

def _get_interfaces():
    # Read the Windows IPv4 address table, including interfaces without a gateway
    if sys.platform != "win32":
        raise OSError("Automatic interface discovery requires Windows")

    get_table = ctypes.WinDLL("iphlpapi").GetIpAddrTable
    get_table.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint32), ctypes.c_int]
    get_table.restype = ctypes.c_uint32

    size = ctypes.c_uint32(0)
    status = get_table(None, ctypes.byref(size), 0)
    for _ in range(3):
        if status != 122:  # ERROR_INSUFFICIENT_BUFFER
            if status == 0 and size.value == 0:
                return []
            raise OSError(f"GetIpAddrTable failed: {status}")
        buffer = ctypes.create_string_buffer(size.value)
        status = get_table(buffer, ctypes.byref(size), 0)
        if status == 0:
            break
    else:
        raise OSError(f"GetIpAddrTable failed: {status}")

    count = ctypes.c_uint32.from_buffer(buffer).value
    offset = _IpAddrTable.rows.offset
    row_size = ctypes.sizeof(_IpAddrRow)
    if offset + count * row_size > len(buffer):
        raise OSError("Invalid IPv4 address table")

    interfaces = set()
    for i in range(count):
        row = _IpAddrRow.from_buffer_copy(buffer, offset + i * row_size)
        if row.type & (0x0008 | 0x0040):  # Disconnected or deleted address
            continue
        # Windows stores IPv4 addresses in network byte order
        address = socket.inet_ntoa(struct.pack("=I", row.address))
        mask = socket.inet_ntoa(struct.pack("=I", row.mask))
        try:
            interface = ipaddress.IPv4Interface(f"{address}/{mask}")
        except ValueError:
            continue
        if interface.ip.is_unspecified or interface.ip.is_loopback or interface.ip.is_multicast:
            continue
        if interface.network.prefixlen == 0 or interface.network.prefixlen >= 31:
            continue
        interfaces.add((address, str(interface.network.broadcast_address)))

    return sorted(interfaces)

def _parse_discovery_response(data: bytes, address):
    try:
        message = data.decode("ascii")
    except UnicodeDecodeError:
        return None

    parts = message.split("|")
    if len(parts) != 3 or parts[0] != DISCOVERY_RESPONSE:
        return None

    try:
        telemetry_port = int(parts[1])
        command_port = int(parts[2])
    except ValueError:
        return None

    if not (1 <= telemetry_port <= 65535 and 1 <= command_port <= 65535):
        return None

    return address[0], telemetry_port, command_port

def connect_to_esp(service: str):
    if service not in ("telemetry", "command"):
        raise ValueError("service must be 'telemetry' or 'command'")
    if sys.platform != "win32":
        raise OSError("This connection module is intended for Windows")

    # One discovery socket per local IPv4 interface
    discoveries = {}
    next_refresh = 0.0
    next_broadcast = 0.0

    print("Searching for tricopter ESP...")

    try:
        while True:
            now = time.monotonic()

            if now >= next_refresh:
                next_refresh = now + INTERFACE_REFRESH_INTERVAL
                try:
                    interfaces = set(_get_interfaces())
                except OSError as error:
                    print(f"Interface detection error: {error}")
                    interfaces = set(discoveries)

                for interface in list(discoveries):
                    if interface not in interfaces:
                        discoveries.pop(interface).close()

                for interface in sorted(interfaces):
                    if interface in discoveries:
                        continue
                    local_ip, broadcast = interface
                    discovery = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    try:
                        discovery.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
                        discovery.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                        discovery.bind((local_ip, 0))
                        discovery.setblocking(False)
                    except OSError as error:
                        discovery.close()
                        print(f"Discovery setup error on {local_ip}: {error}")
                        continue
                    discoveries[interface] = discovery
                    print(f"Discovery interface: {local_ip} -> {broadcast}")
                    next_broadcast = 0.0

            if not discoveries:
                time.sleep(max(0.0, min(0.2, next_refresh - time.monotonic())))
                continue

            if now >= next_broadcast:
                for (local_ip, broadcast), discovery in discoveries.items():
                    try:
                        discovery.sendto(DISCOVERY_REQUEST, (broadcast, DISCOVERY_PORT))
                    except OSError as error:
                        print(f"Discovery send error on {local_ip}: {error}")
                next_broadcast = now + DISCOVERY_INTERVAL

            wait_time = max(0.0, min(next_broadcast, next_refresh) - time.monotonic())
            readable, _, _ = select.select(list(discoveries.values()), [], [], wait_time)

            for interface, discovery in discoveries.items():
                if discovery not in readable:
                    continue
                local_ip, _ = interface
                while True:
                    try:
                        data, address = discovery.recvfrom(256)
                    except BlockingIOError:
                        break
                    except OSError as error:
                        print(f"Discovery receive error: {error}")
                        break

                    result = _parse_discovery_response(data, address)
                    if result is None:
                        continue

                    esp_ip, telemetry_port, command_port = result
                    tcp_port = telemetry_port if service == "telemetry" else command_port
                    print(f"ESP found: {esp_ip} (telemetry {telemetry_port}, command {command_port})")
                    print(f"Connecting to {service} TCP {esp_ip}:{tcp_port} via {local_ip}...")

                    tcp = None
                    try:
                        # Bind TCP to the responding discovery interface
                        tcp = socket.create_connection((esp_ip, tcp_port), timeout=TCP_CONNECT_TIMEOUT, source_address=(local_ip, 0))
                        tcp.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                        tcp.settimeout(None)
                        print(f"{service.capitalize()} connected")
                        return tcp, esp_ip, tcp_port
                    except OSError as error:
                        if tcp is not None:
                            tcp.close()
                        print(f"TCP connection failed: {error}")
                        print("Continuing discovery...")
                        next_broadcast = 0.0
                        break

    finally:
        for discovery in discoveries.values():
            discovery.close()
