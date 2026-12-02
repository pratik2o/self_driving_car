#!/usr/bin/env python3
"""
pico_tool.py - MicroPython code uploader and runner for Raspberry Pi -> Pico.
Communicates directly with MicroPython's built-in Raw REPL over serial.
Does NOT require any special code installed on the Pico!
"""

import sys
import os
import glob
import time
import argparse
import base64

try:
    import serial
except ImportError:
    sys.exit("Error: 'pyserial' is not installed. Install with: sudo apt-get install python3-serial")


def auto_detect_port():
    """Detect Raspberry Pi Pico serial port (/dev/ttyACM* or /dev/ttyUSB*)."""
    ports = glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")
    if not ports:
        return None
    return ports[0]


class PicoRawRepl:
    """Interface to MicroPython's Raw REPL."""

    def __init__(self, port=None, baudrate=115200, timeout=3.0):
        self.port = port or auto_detect_port()
        if not self.port:
            raise RuntimeError(
                "No Pico found! Check USB connection (/dev/ttyACM* or /dev/ttyUSB*)."
            )
        self.baudrate = baudrate
        self.timeout = timeout
        self.ser = None

    def connect(self):
        try:
            self.ser = serial.Serial(self.port, baudrate=self.baudrate, timeout=self.timeout)
        except (PermissionError, serial.SerialException) as e:
            if "Permission denied" in str(e) or isinstance(e, PermissionError):
                raise PermissionError(
                    f"Permission denied for '{self.port}'.\n"
                    "Grant permission on your Raspberry Pi by running:\n"
                    f"  sudo usermod -a -G dialout $USER\n"
                    f"  sudo chmod 666 {self.port}"
                ) from e
            raise RuntimeError(f"Failed to open port {self.port}: {e}") from e
        except Exception as e:
            raise RuntimeError(f"Failed to open port {self.port}: {e}") from e

        self.enter_raw_repl()

    def disconnect(self):
        if self.ser and self.ser.is_open:
            try:
                self.exit_raw_repl()
            except Exception:
                pass
            self.ser.close()

    def enter_raw_repl(self):
        """Interrupt any running script and enter Raw REPL (Ctrl-A)."""
        # Send Ctrl-C twice to break out of loops
        self.ser.write(b"\r\x03\x03")
        time.sleep(0.1)
        self.ser.reset_input_buffer()

        # Send Ctrl-A to enter Raw REPL
        self.ser.write(b"\r\x01")
        time.sleep(0.1)

        # Wait for raw REPL prompt: 'raw REPL; CTRL-B to exit\r\n>'
        data = self._read_until(b"raw REPL; CTRL-B to exit\r\n>")
        if not data:
            # Try once more
            self.ser.write(b"\r\x03\x01")
            time.sleep(0.1)
            data = self._read_until(b"raw REPL; CTRL-B to exit\r\n>")
            if not data:
                raise RuntimeError(
                    "Could not enter Raw REPL on Pico. Make sure MicroPython is installed!"
                )

    def exit_raw_repl(self):
        """Exit Raw REPL back to normal REPL (Ctrl-B)."""
        if self.ser and self.ser.is_open:
            self.ser.write(b"\r\x02")

    def soft_reset(self):
        """Soft reset the Pico into normal mode so main.py runs automatically."""
        if not self.ser or not self.ser.is_open:
            return
        # Exit raw REPL back to normal REPL
        self.ser.write(b"\r\x02")
        time.sleep(0.1)
        # Ctrl-D in normal REPL triggers soft reset & runs main.py
        self.ser.write(b"\x04")
        time.sleep(0.5)

    def _read_until(self, expected, timeout=None):
        timeout = timeout or self.timeout
        start = time.time()
        buf = bytearray()
        while time.time() - start < timeout:
            chunk = self.ser.read(self.ser.in_waiting or 1)
            if chunk:
                buf.extend(chunk)
                if expected in buf:
                    return buf
            else:
                time.sleep(0.01)
        return buf if expected in buf else None

    def exec_raw(self, code_str, timeout=10.0):
        """Execute a Python string in Raw REPL and return (stdout, stderr)."""
        self.ser.reset_input_buffer()
        # In raw REPL, write code bytes followed by Ctrl-D (EOT)
        payload = code_str.encode("utf-8") + b"\x04"
        self.ser.write(payload)

        # Pico replies with 'OK' confirmation
        resp = self.ser.read(2)
        if resp != b"OK":
            # If prompt was not ready, read rest of buffer for diagnosis
            rest = self.ser.read(self.ser.in_waiting)
            raise RuntimeError(f"Pico did not acknowledge command. Got: {resp + rest}")

        # Read output until first \x04 (stdout delimiter), then second \x04 (stderr delimiter)
        stdout_buf = bytearray()
        stderr_buf = bytearray()
        start = time.time()
        state = 0  # 0: reading stdout, 1: reading stderr, 2: finished

        while time.time() - start < timeout and state < 2:
            n = self.ser.in_waiting or 1
            chunk = self.ser.read(n)
            if not chunk:
                time.sleep(0.01)
                continue

            for byte in chunk:
                b = bytes([byte])
                if state == 0:
                    if b == b"\x04":
                        state = 1
                    else:
                        stdout_buf.extend(b)
                elif state == 1:
                    if b == b"\x04":
                        state = 2
                    else:
                        stderr_buf.extend(b)
                elif state == 2:
                    break

        # Consume trailing prompt '>' if present
        if self.ser.in_waiting:
            self.ser.read(self.ser.in_waiting)

        return stdout_buf.decode("utf-8", errors="replace"), stderr_buf.decode("utf-8", errors="replace")

    def upload_file(self, local_path, remote_path=None, chunk_size=256):
        """Upload a local file to the Pico filesystem using base64 encoding."""
        if not os.path.isfile(local_path):
            raise FileNotFoundError(f"Local file not found: {local_path}")

        if not remote_path:
            remote_path = os.path.basename(local_path)

        with open(local_path, "rb") as f:
            content = f.read()

        total_bytes = len(content)
        print(f"[*] Uploading '{local_path}' -> Pico:'{remote_path}' ({total_bytes} bytes)...")

        # Initialize file for writing on Pico
        cmd_open = f"""
import ubinascii
f = open({remote_path!r}, 'wb')
f.close()
"""
        stdout, stderr = self.exec_raw(cmd_open)
        if stderr:
            raise RuntimeError(f"Failed to prepare file on Pico: {stderr}")

        # Write in chunks
        sent = 0
        for i in range(0, total_bytes, chunk_size):
            chunk = content[i : i + chunk_size]
            b64_chunk = base64.b64encode(chunk).decode("ascii")
            cmd_append = f"""
f = open({remote_path!r}, 'ab')
f.write(ubinascii.a2b_base64({b64_chunk!r}))
f.close()
"""
            stdout, stderr = self.exec_raw(cmd_append)
            if stderr:
                raise RuntimeError(f"Error while writing chunk: {stderr}")
            sent += len(chunk)
            pct = int(sent / total_bytes * 100)
            sys.stdout.write(f"\r    Progress: {sent}/{total_bytes} bytes ({pct}%)")
            sys.stdout.flush()

        print("\n[+] Upload complete!")

    def list_files(self):
        """List files and sizes on Pico."""
        code = """
import os
for f in os.listdir():
    try:
        s = os.stat(f)[6]
        print(f"{s:>8} bytes  {f}")
    except:
        print(f"         dir  {f}")
"""
        stdout, stderr = self.exec_raw(code)
        if stderr:
            print("Error:", stderr)
        else:
            print("Files on Pico:")
            print(stdout.strip() or "  (No files found)")

    def cat_file(self, filename):
        """Print content of a file on Pico."""
        code = f"""
try:
    with open({filename!r}, 'r') as f:
        print(f.read(), end='')
except Exception as e:
    print('Error:', e)
"""
        stdout, stderr = self.exec_raw(code)
        print(stdout, end="")
        if stderr:
            print("Error:", stderr, file=sys.stderr)

    def remove_file(self, filename):
        """Delete a file on Pico."""
        code = f"""
import os
try:
    os.remove({filename!r})
    print('Deleted', {filename!r})
except Exception as e:
    print('Error:', e)
"""
        stdout, stderr = self.exec_raw(code)
        print(stdout.strip())
        if stderr:
            print("Error:", stderr, file=sys.stderr)


def main():
    parser = argparse.ArgumentParser(description="Raspberry Pi to Pico MicroPython Code Tool")
    parser.add_argument("-p", "--port", help="Serial port (default: auto-detect)", default=None)
    parser.add_argument("-b", "--baud", help="Baud rate (default: 115200)", type=int, default=115200)

    subparsers = parser.add_subparsers(dest="action", help="Action to perform")

    # Upload command
    p_upload = subparsers.add_parser("upload", help="Upload a file to Pico")
    p_upload.add_argument("local_file", help="Path to local file on Pi")
    p_upload.add_argument("remote_file", nargs="?", default=None, help="Destination filename on Pico (default: same name)")

    # Run command
    p_run = subparsers.add_parser("run", help="Run a local Python script on the Pico in RAM")
    p_run.add_argument("local_file", help="Path to local python file")

    # Exec command
    p_exec = subparsers.add_parser("exec", help="Execute a one-line Python snippet on Pico")
    p_exec.add_argument("code", help="MicroPython code snippet to execute")

    # List files command
    subparsers.add_parser("ls", help="List files on Pico flash")

    # Cat command
    p_cat = subparsers.add_parser("cat", help="View a file on Pico flash")
    p_cat.add_argument("filename", help="Filename on Pico")

    # Remove command
    p_rm = subparsers.add_parser("rm", help="Remove a file from Pico flash")
    p_rm.add_argument("filename", help="Filename on Pico")

    # Reset command
    subparsers.add_parser("reset", help="Soft reset Pico (runs main.py if present)")

    args = parser.parse_args()

    if not args.action:
        parser.print_help()
        sys.exit(0)

    try:
        pico = PicoRawRepl(port=args.port, baudrate=args.baud)
        print(f"[*] Connecting to Pico on {pico.port}...")
        pico.connect()
    except Exception as e:
        print(f"[-] Connection Error: {e}")
        sys.exit(1)

    try:
        if args.action == "upload":
            pico.upload_file(args.local_file, args.remote_file)
        elif args.action == "run":
            with open(args.local_file, "r") as f:
                code = f.read()
            print(f"[*] Executing '{args.local_file}' on Pico...")
            stdout, stderr = pico.exec_raw(code, timeout=30.0)
            if stdout:
                print(stdout, end="")
            if stderr:
                print(stderr, end="", file=sys.stderr)
        elif args.action == "exec":
            stdout, stderr = pico.exec_raw(args.code)
            if stdout:
                print(stdout, end="")
            if stderr:
                print(stderr, end="", file=sys.stderr)
        elif args.action == "ls":
            pico.list_files()
        elif args.action == "cat":
            pico.cat_file(args.filename)
        elif args.action == "rm":
            pico.remove_file(args.filename)
        elif args.action == "reset":
            print("[*] Soft resetting Pico...")
            pico.soft_reset()
            print("[+] Reset signal sent!")
    finally:
        pico.disconnect()


if __name__ == "__main__":
    main()
