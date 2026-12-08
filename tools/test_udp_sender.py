"""Send test CRTP-over-UDP setpoint packets to the ESP32 drone Wi-Fi AP."""

import argparse
import socket
import struct
import time


def build_crtp_setpoint(roll: float, pitch: float, yaw: float, thrust: int) -> bytes:
    # Header: port=0x03 (CRTP_PORT_SETPOINT), channel=0 -> 0x30
    header = 0x30
    thrust_clamped = max(0, min(65535, thrust))
    return struct.pack("<BfffH", header, roll, pitch, yaw, thrust_clamped)


def main() -> None:
    parser = argparse.ArgumentParser(description="Test ESP32 drone Wi-Fi UDP link")
    parser.add_argument("--ip", default="192.168.43.42", help="ESP32 AP IP")
    parser.add_argument("--port", type=int, default=2390, help="UDP port")
    parser.add_argument("--roll", type=float, default=5.0, help="Roll setpoint")
    parser.add_argument("--pitch", type=float, default=-2.5, help="Pitch setpoint")
    parser.add_argument("--yaw", type=float, default=1.0, help="Yaw setpoint")
    parser.add_argument("--thrust", type=int, default=20000, help="Thrust (0..65535)")
    parser.add_argument("--rate", type=float, default=20.0, help="Packets per second")
    parser.add_argument("--duration", type=float, default=3.0, help="Seconds to send")
    args = parser.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    packet = build_crtp_setpoint(args.roll, args.pitch, args.yaw, args.thrust)
    interval = 1.0 / max(args.rate, 1.0)
    end_time = time.time() + args.duration

    sent = 0
    while time.time() < end_time:
        sock.sendto(packet, (args.ip, args.port))
        sent += 1
        time.sleep(interval)

    # Send meta stop command (port=0x07, channel=1 -> 0x71, cmd=0)
    sock.sendto(bytes([0x71, 0x00]), (args.ip, args.port))
    print(f"Sent {sent} setpoint packets + stop command to {args.ip}:{args.port}")


if __name__ == "__main__":
    main()
