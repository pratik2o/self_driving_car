#!/usr/bin/env python3
"""
radio_sender.py - Forwards raw USB HID Joystick inputs over UDP to Raspberry Pi 5.

Runs on client computer (Linux, macOS, Windows).
Connects to RadioMaster Pocket (or any EdgeTX transmitter in USB Joystick mode)
and streams raw axis and button states via UDP JSON packets.
"""

import argparse
import json
import os
import socket
import sys
import time


def parse_args():
    parser = argparse.ArgumentParser(
        description="Forward RadioMaster Pocket USB HID inputs over UDP to Pi 5 teleop node."
    )
    parser.add_argument(
        "--host",
        type=str,
        default="127.0.0.1",
        help="IP address of Raspberry Pi (e.g. 192.168.137.200). Default: 127.0.0.1",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=5005,
        help="UDP destination port on Pi (default: 5005).",
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=30.0,
        help="Packet transmission rate in Hz (default: 30).",
    )
    parser.add_argument(
        "--print",
        dest="print_values",
        action="store_true",
        help="Display real-time live axis and button values in console.",
    )
    parser.add_argument(
        "--config",
        type=str,
        default=None,
        help="Path to mapping config (optional reference for user).",
    )
    return parser.parse_args()


def init_joystick(pg):
    """Attempt to detect and initialize the first available joystick."""
    pg.joystick.quit()
    pg.joystick.init()
    count = pg.joystick.get_count()
    if count == 0:
        return None

    js = pg.joystick.Joystick(0)
    js.init()
    return js


def main():
    args = parse_args()

    # Suppress Pygame audio/video initialization warnings
    os.environ["PYGAME_HIDE_SUPPORT_PROMPT"] = "1"
    try:
        import pygame
    except ImportError:
        sys.exit(
            "Error: 'pygame' is not installed.\n"
            "Please run:\n"
            "    pip install -r requirements.txt\n"
            "or: pip install pygame"
        )

    rate_hz = max(1.0, min(100.0, args.rate))
    period = 1.0 / rate_hz

    # Initialize Pygame core and joystick subsystem
    pygame.init()
    pygame.joystick.init()

    # Create UDP socket
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dest_addr = (args.host, args.port)

    print("==========================================================")
    print("      RadioMaster Pocket UDP Teleop Sender                ")
    print("==========================================================")
    print(f" Target Pi Address : {args.host}:{args.port}")
    print(f" Streaming Rate    : {rate_hz} Hz ({period * 1000:.1f} ms period)")
    print(f" Live Monitor      : {'ENABLED' if args.print_values else 'DISABLED'}")
    if args.config:
        print(f" Config Reference  : {args.config}")
    print(" Press Ctrl+C to stop.\n")

    js = None
    seq = 0
    was_disconnected = False

    try:
        while True:
            t_start = time.time()

            # Process internal Pygame event queue
            pygame.event.pump()

            # Connect or reconnect joystick if missing
            if js is None or not js.get_init():
                js = init_joystick(pygame)
                if js is None:
                    if not was_disconnected:
                        print("\n[WARN] No joystick found! Connect RadioMaster via USB and select 'USB Joystick (HID)'. Waiting...")
                        was_disconnected = True
                    time.sleep(0.5)
                    continue

            # Connection restored or established
            if was_disconnected:
                print(f"\n[INFO] Connected to joystick: '{js.get_name()}' ({js.get_numaxes()} axes, {js.get_numbuttons()} buttons)")
                was_disconnected = False

            # Read raw values (no mapping applied here)
            try:
                num_axes = js.get_numaxes()
                num_buttons = js.get_numbuttons()

                raw_axes = [round(float(js.get_axis(i)), 4) for i in range(num_axes)]
                raw_buttons = [int(js.get_button(i)) for i in range(num_buttons)]
            except pygame.error as err:
                print(f"\n[WARN] Joystick read error ({err}). Device disconnected. Waiting...")
                js = None
                was_disconnected = True
                continue

            # Construct raw JSON packet
            packet = {
                "seq": seq,
                "t": round(time.time(), 4),
                "axes": raw_axes,
                "buttons": raw_buttons,
            }
            seq = (seq + 1) & 0x7FFFFFFF

            # Transmit UDP datagram
            payload = json.dumps(packet).encode("utf-8")
            try:
                sock.sendto(payload, dest_addr)
            except OSError as e:
                if args.print_values:
                    sys.stdout.write(f"\r[WARN] Socket sendto error: {e}   ")
                    sys.stdout.flush()

            # Live console monitor
            if args.print_values:
                axes_str = " ".join([f"A{i}:{v:+.2f}" for i, v in enumerate(raw_axes)])
                btn_str = "".join([str(b) for b in raw_buttons])
                sys.stdout.write(f"\r[Seq {seq % 10000:04d}] Axes: [{axes_str}] | Btns: [{btn_str}]   ")
                sys.stdout.flush()

            # Maintain constant rate
            elapsed = time.time() - t_start
            sleep_time = period - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

    except KeyboardInterrupt:
        print("\n[INFO] Sender stopped by user.")
    finally:
        sock.close()
        pygame.quit()


if __name__ == "__main__":
    main()
