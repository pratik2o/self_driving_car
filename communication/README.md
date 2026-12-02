# Serial Communication Tools (`communication/`)

This folder contains low-level USB serial tools to communicate directly with the Pico via MicroPython's built-in **Raw REPL**.

## Files
- `pico_tool.py`: CLI tool for uploading MicroPython scripts, executing commands, and inspecting files on the Pico.

## Usage Commands

### Upload a file to Pico flash
```bash
python3 pico_tool.py upload ../pico_firmware/main.py main.py
```

### Soft-reset Pico (reboots and executes `main.py`)
```bash
python3 pico_tool.py reset
```

### Run a script in RAM on the fly (does not write to flash)
```bash
python3 pico_tool.py run /path/to/test_script.py
```

### Run a one-line MicroPython snippet
```bash
python3 pico_tool.py exec "import machine; print(machine.unique_id())"
```

### List files currently stored on Pico flash
```bash
python3 pico_tool.py ls
```

