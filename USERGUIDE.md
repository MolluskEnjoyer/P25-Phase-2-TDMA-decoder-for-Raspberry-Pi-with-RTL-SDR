# P25 Phase 2 Decoder — User Guide

A lightweight command-line decoder for APCO-25 Phase 2 (TIA-102.BBAC) HDQPSK
trunked radio communications. No GUI — pure C, fast, and configurable.

---

## Table of Contents

1. [System Requirements](#1-system-requirements)
2. [Building from Source](#2-building-from-source)
3. [Quick Start](#3-quick-start)
4. [Command-Line Reference](#4-command-line-reference)
5. [Configuration File](#5-configuration-file)
6. [Input Sources & File Formats](#6-input-sources--file-formats)
7. [RTL-SDR Setup](#7-rtl-sdr-setup)
8. [Understanding P25 Phase 2](#8-understanding-p25-phase-2)
9. [Scramble Parameters](#9-scramble-parameters)
10. [Tuning DSP Settings](#10-tuning-dsp-settings)
11. [Output & Logging](#11-output--logging)
12. [RadioReference Lookups](#12-radioreference-lookups)
13. [Web Control Interface](#13-web-control-interface)
14. [Worked Examples](#14-worked-examples)
15. [Troubleshooting](#15-troubleshooting)
16. [Appendix: Protocol Reference](#16-appendix-protocol-reference)

---

## 1. System Requirements

| Component      | Minimum                          | Recommended                     |
|----------------|----------------------------------|---------------------------------|
| OS             | Windows 10, Linux (any), macOS   | Windows 11, Ubuntu 22.04+      |
| CPU            | Any x86_64 or ARM64              | 1 GHz+ single core             |
| RAM            | 8 MB free                        | 32 MB                          |
| Disk           | 200 KB (binary)                  | 5 MB (with recordings/logs)    |
| C Compiler     | GCC 8+, Clang 10+, or MSVC 2019 | GCC 12+ / MSYS2 on Windows     |
| RTL-SDR dongle | Optional (for live capture)      | RTL-SDR Blog V3/V4             |

### Software Dependencies

**Required (all platforms):**
- C99-compatible compiler
- Standard C math library (`libm`)

**Optional (for live RTL-SDR capture):**
- `librtlsdr` (≥ 0.6)
- `libusb-1.0`

**Optional (for live audio output):**
- `libasound2-dev` (ALSA development headers, Linux only)

**Optional (for RadioReference.com lookups):**
- `libcurl4-openssl-dev` (libcurl development headers)

**Optional (for web control interface):**
- `libmicrohttpd-dev` (GNU libmicrohttpd, Linux only)

---

## 2. Building from Source

### Windows (MSYS2 / MinGW)

If you have MSYS2 installed (e.g., at `C:\msys64`):

```powershell
# Set GCC in your PATH (adjust path to match your install)
$env:PATH = "C:\msys64\ucrt64\bin;$env:PATH"

# Build (file input only)
cd p25p2-decoder
gcc -std=c99 -O2 -Wall -Wextra -Wpedantic -o p25p2_decoder.exe ^
    src/main.c src/config.c src/dsp.c src/p25p2_framer.c ^
    src/p25p2_decode.c src/error_correct.c src/source.c src/output.c -lm

# Or use the build script
build.bat
```

**With RTL-SDR support (requires librtlsdr-dev in MSYS2):**

```powershell
# Install librtlsdr in MSYS2 first:
# pacman -S mingw-w64-ucrt-x86_64-rtl-sdr

gcc -std=c99 -O2 -Wall -Wextra -DUSE_RTLSDR -o p25p2_decoder.exe ^
    src/main.c src/config.c src/dsp.c src/p25p2_framer.c ^
    src/p25p2_decode.c src/error_correct.c src/source.c src/output.c ^
    -lm -lrtlsdr -lusb-1.0
```

### Linux / macOS

```bash
cd p25p2-decoder

# Basic build (file input only)
make

# With RTL-SDR support
make RTLSDR=1

# With RTL-SDR + live audio output (ALSA)
make RTLSDR=1 ALSA=1

# Full build (RTL-SDR + ALSA + RadioReference)
make RTLSDR=1 ALSA=1 CURL=1

# Full build with web interface
make RTLSDR=1 ALSA=1 CURL=1 WEB=1

# Debug build
make DEBUG=1

# Cross-compile for ARM (e.g. Raspberry Pi)
make CC=aarch64-linux-gnu-gcc RTLSDR=1 ALSA=1

# Install system-wide (Linux)
sudo make install
```

**Install RTL-SDR and ALSA libraries on Linux first:**

```bash
# Debian / Ubuntu / Raspberry Pi OS
sudo apt install librtlsdr-dev libusb-1.0-0-dev libasound2-dev libcurl4-openssl-dev libmicrohttpd-dev

# Fedora / RHEL
sudo dnf install rtl-sdr-devel libusb1-devel

# Arch Linux
sudo pacman -S rtl-sdr libusb

# macOS (Homebrew)
brew install librtlsdr libusb
```

### Verify the Build

```
./p25p2_decoder --help
```

You should see the usage banner with all options listed.

---

## 3. Quick Start

### Decode a pre-recorded IQ file

```bash
# Raw unsigned 8-bit IQ file (from rtl_sdr)
./p25p2_decoder -f capture.raw -t u8 -r 25000 -v

# WAV baseband recording (signed 16-bit)
./p25p2_decoder -f baseband.wav -t s16 -v

# 32-bit float IQ recording
./p25p2_decoder -f recording.f32 -t f32 -r 25000
```

### Decode with known scramble parameters

```bash
./p25p2_decoder -f capture.raw -t u8 -w 0xBEE00 -s 0x1C7 -n 0x1C1
```

### Use a config file

```bash
./p25p2_decoder -c config/p25p2.conf
```

### Live RTL-SDR capture (requires RTLSDR build)

```bash
./p25p2_decoder -c rtlsdr.conf
```

### Trunking mode with live audio (requires RTLSDR + ALSA build)

```bash
# Build with RTL-SDR and ALSA support
make RTLSDR=1 ALSA=1

# Follow a single talkgroup with audio output
./p25p2_decoder --trunk --control-freq 851000000 -g 1234 --audio

# Follow multiple talkgroups
./p25p2_decoder --trunk --control-freq 851000000 -g 1234 -g 5678 --audio -v

# Follow all talkgroups (scanner mode)
./p25p2_decoder --trunk --control-freq 851000000 --follow-all --audio

# Trunking via config file
./p25p2_decoder -c trunking.conf
```

### Raspberry Pi CM4 setup

```bash
# Install dependencies
sudo apt install build-essential librtlsdr-dev libasound2-dev libcurl4-openssl-dev

# Build for Pi
make RTLSDR=1 ALSA=1 CURL=1 WEB=1

# Force audio to 3.5mm headphone jack
amixer cset numid=3 1

# Run with audio
./p25p2_decoder --trunk --control-freq 851000000 -g 1234 --audio --volume 80
```

---

## 4. Command-Line Reference

```
p25p2_decoder [OPTIONS]
```

| Option                    | Description                                      |
|---------------------------|--------------------------------------------------|
| `-c, --config <file>`    | Load settings from a configuration file          |
| `-f, --file <path>`      | Path to an IQ recording file                     |
| `-t, --type <type>`      | File format: `u8`, `s16`, or `f32`               |
| `-r, --rate <Hz>`        | Sample rate in Hz (default: 25000)               |
| `-w, --wacn <hex>`       | WACN for descrambling (disables auto-detect)     |
| `-s, --system <hex>`     | System ID for descrambling (disables auto-detect) |
| `-n, --nac <hex>`        | NAC for descrambling (disables auto-detect)      |
| `-v, --verbose`          | Increase verbosity (repeat for more: `-v -v`)    |
| `-q, --quiet`            | Minimal output (errors only)                     |
| `-o, --output <file>`    | Log decoded output to a file                     |
| `--no-auto-scramble`     | Don't auto-detect scramble from network status   |
| `--help`                 | Show help message                                |

### Trunking Options

| Option                    | Description                                      |
|---------------------------|--------------------------------------------------|
| `--trunk`                | Enable trunking mode (monitor control channel)   |
| `--control-freq <Hz>`    | P25 control channel frequency in Hz              |
| `-g, --tg <ID>`         | Talkgroup ID to follow (repeatable)              |
| `--follow-all`           | Follow all talkgroups (scanner mode)             |
| `--audio`                | Enable live ALSA audio output                    |
| `--audio-device <name>`  | ALSA device name (default: `default`)            |
| `--volume <0-100>`       | Audio output volume (default: 80)                |

### RadioReference Options

| Option                    | Description                                      |
|---------------------------|--------------------------------------------------|
| `--rr-user <name>`       | RadioReference.com username (premium required)   |
| `--rr-pass <pass>`       | RadioReference.com password                      |
| `--rr-zipcode <zip>`     | Find P25 systems near this zip code              |
| `--rr-system <ID>`       | List talkgroups for this system ID               |
| `--rr-search <term>`     | Filter talkgroup results by keyword              |

### Web Interface Options

| Option                    | Description                                      |
|---------------------------|--------------------------------------------------|
| `--web`                  | Start web control interface instead of CLI mode  |
| `--web-port <port>`      | Web server port (default: 8080)                  |
| `--www-dir <path>`       | Path to web UI files (default: `./www`)          |

**Notes:**
- `-w`, `-s`, `-n` accept both hex (`0xBEE00`) and decimal (`778752`).
- Specifying any scramble parameter automatically disables auto-detect.
- `-v` can be stacked: `-v` = normal, `-v -v` = verbose, `-v -v -v` = debug.
- Config file options and command-line options can be mixed; CLI wins.

---

## 5. Configuration File

The config file uses a simple INI format. Copy and edit the template:

```bash
cp config/p25p2.conf my_system.conf
```

### Full Annotated Example

```ini
# ─── SOURCE ───────────────────────────────────────────────────
[source]
# Choose one: file_u8, file_s16, file_f32, rtlsdr
type = file_u8

# For file sources — path to the IQ recording
file = /path/to/capture.raw

# For RTL-SDR — hardware settings
device = 0                  # Device index (0 = first dongle)
frequency = 851000000       # Center frequency in Hz (851.0 MHz)
sample_rate = 250000        # RTL-SDR sample rate (≥225001 Hz)
gain = 0                    # Gain in tenths of dB (0 = auto)
ppm = 0                     # Frequency correction in PPM

# Channel offset from center frequency (Hz)
# Use when your recording or SDR is not exactly centered on the P25 channel
channel_offset = 0

# Decimation factor
# RTL-SDR minimum rate is 225001 Hz but P25P2 needs ~25000 Hz
# Set decimation = 10 with sample_rate = 250000 → effective rate = 25000
decimation = 1

# ─── SCRAMBLING ───────────────────────────────────────────────
[scramble]
# Auto-detect from Network Status Broadcast messages on the control channel
auto_detect = true

# Or provide your system's parameters manually (hex or decimal)
# Setting these and auto_detect = false is more reliable for known systems
# wacn = 0xBEE00
# system = 0x1C7
# nac = 0x1C1

# ─── DSP TUNING ──────────────────────────────────────────────
[dsp]
symbol_rate = 6000          # P25 Phase 2 standard: always 6000
agc_target = 1.0            # AGC target amplitude (1.0 is fine)
symbol_timing_gain = 0.1    # Symbol timing loop gain (0.05–0.2)
pll_bandwidth = 3           # PLL bandwidth: 1=narrow ... 5=wide

# ─── OUTPUT ──────────────────────────────────────────────────
[output]
mode = console              # console, file, or both
file = decode.log           # Log file path (used with file/both modes)
timestamps = true           # Prefix each line with HH:MM:SS
verbosity = 1               # 0=minimal, 1=normal, 2=verbose, 3=debug
```

---

## 6. Input Sources & File Formats

### Unsigned 8-bit IQ (`u8`)

This is the native output format from `rtl_sdr` and many RTL-SDR recording tools.

- **Format:** Interleaved I, Q as unsigned 8-bit integers (0–255)
- **Center:** 127.5 represents zero
- **Tools that produce this:** `rtl_sdr`, `rtl_tcp`, CubicSDR (raw export)

**How to capture:**
```bash
# Record 60 seconds of P25 at 851.0 MHz, 250000 Hz sample rate
rtl_sdr -f 851000000 -s 250000 -g 40 -n 15000000 capture.raw
```

### Signed 16-bit IQ (`s16`)

Common SDR recording format, also used by WAV files.

- **Format:** Interleaved I, Q as signed 16-bit integers (little-endian)
- **Range:** -32768 to +32767
- **Tools that produce this:** SDR#, GQRX (WAV export), Audacity
- **WAV support:** The decoder auto-detects RIFF/WAV headers and skips them

**How to record in GQRX:**
1. Tune to the P25 channel
2. Set bandwidth to 12.5 kHz
3. Click **Record** (saves as WAV)
4. Use the saved `.wav` file directly

### 32-bit Float IQ (`f32`)

Used by GNU Radio and some professional SDR tools.

- **Format:** Interleaved I, Q as 32-bit IEEE 754 floats
- **Range:** Typically -1.0 to +1.0
- **Tools that produce this:** GNU Radio (`file_sink`), SigDigger

### Sample Rate Requirements

| Sample Rate | Status     | Notes                                    |
|-------------|------------|------------------------------------------|
| 25,000 Hz   | ✅ Optimal  | ~4.17 samples per symbol, native P25P2  |
| 48,000 Hz   | ✅ Good     | 8 samples/symbol, common sound card rate |
| 50,000 Hz   | ✅ Good     | Use with decimation=2 from 100k capture  |
| 250,000 Hz  | ✅ w/decim  | Common RTL-SDR rate, use decimation=10   |
| 12,000 Hz   | ❌ Too low  | Below Nyquist for 6000 sym/s             |

**Rule:** Sample rate must be > 2× symbol rate (12,000 Hz). Ideal: 24,000–50,000 Hz.

---

## 7. RTL-SDR Setup

### What You Need

1. **RTL-SDR dongle** — RTL-SDR Blog V3 or V4 recommended ($30–$35)
2. **Antenna** — Scanner antenna or discone for 700–950 MHz band
3. **librtlsdr** — Driver library (see [Building from Source](#2-building-from-source))
4. **Build with RTLSDR=1** — The decoder must be compiled with RTL-SDR support

### Step 1: Install RTL-SDR Drivers

**Windows (Zadig + MSYS2):**

1. **Install Zadig** — Download from https://zadig.akeo.ie/
2. Plug in your RTL-SDR dongle
3. Open Zadig → Options → List All Devices
4. Select "Bulk-In, Interface (Interface 0)" from the dropdown
5. Set driver to **WinUSB** → click "Replace Driver"
6. In MSYS2 terminal, install the library:
   ```bash
   pacman -S mingw-w64-ucrt-x86_64-rtl-sdr
   ```

**Linux:**

```bash
# Install drivers
sudo apt install rtl-sdr librtlsdr-dev

# Add udev rules so you don't need root
sudo cp /usr/share/doc/rtl-sdr/rtl-sdr.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger

# Blacklist the default DVB-T driver (it conflicts)
echo 'blacklist dvb_usb_rtl28xxu' | sudo tee /etc/modprobe.d/blacklist-rtlsdr.conf
sudo modprobe -r dvb_usb_rtl28xxu
```

**Verify the dongle works:**
```bash
rtl_test -t
# Should show: "Found 1 device(s)..." with tuner type
```

### Step 2: Build the Decoder with RTL-SDR

```bash
# Linux
make clean && make RTLSDR=1

# Windows (MSYS2)
$env:PATH = "C:\msys64\ucrt64\bin;$env:PATH"
gcc -std=c99 -O2 -DUSE_RTLSDR -o p25p2_decoder.exe ^
    src/main.c src/config.c src/dsp.c src/p25p2_framer.c ^
    src/p25p2_decode.c src/error_correct.c src/source.c src/output.c ^
    -lm -lrtlsdr -lusb-1.0
```

### Step 3: Create an RTL-SDR Config File

```ini
# rtlsdr_live.conf — Live P25 Phase 2 decoding via RTL-SDR

[source]
type = rtlsdr
device = 0
frequency = 851000000       # ← Your P25 channel frequency in Hz
sample_rate = 250000        # RTL-SDR capture rate
gain = 400                  # 40.0 dB (value is in tenths of dB)
ppm = 0                     # Your dongle's PPM correction
decimation = 10             # 250000 / 10 = 25000 Hz processing rate
channel_offset = 0          # Offset if channel isn't exactly centered

[scramble]
auto_detect = true          # Let the decoder find WACN/SYS/NAC
# Or set manually for faster lock:
# auto_detect = false
# wacn = 0xBEE00
# system = 0x1C7
# nac = 0x1C1

[dsp]
symbol_rate = 6000
pll_bandwidth = 4           # Wider PLL for live SDR (more drift tolerance)
symbol_timing_gain = 0.1

[output]
mode = both
file = live_decode.log
timestamps = true
verbosity = 1
```

### Step 4: Run It

```bash
./p25p2_decoder -c rtlsdr_live.conf
```

**Expected output:**
```
P25 Phase 2 Decoder v1.0.0 - Starting...
RTL-SDR: freq=851.000000 MHz, rate=250000 Hz, gain=manual
Decoding... (Ctrl+C to stop)

*** SYNC ACQUIRED ***
[TS1] TS1/1: SACCH-S
[TS1]   NET_STATUS: WACN=0xBEE00 SYS=0x1C7 NAC=0x1C1
*** SCRAMBLE DETECTED: WACN=0xBEE00 SYS=0x1C7 NAC=0x1C1
[TS1] TS2/2: VOICE-4
[TS2] TS3/1: SACCH-S
[TS2]   PTT: SRC=1234567 GRP=100
[TS2] TS4/2: VOICE-4
...
```

### RTL-SDR Tips

- **Gain:** Start with `gain = 0` (auto) then try manual values. For most urban
  P25 systems, 35–42 dB works well. Value is in **tenths of dB** (e.g., `400` = 40.0 dB).
- **PPM correction:** Use `rtl_test -p` to measure your dongle's PPM offset
  over a few minutes, then set `ppm` in the config.
- **Sample rate:** RTL-SDR minimum is ~225 kHz. Use `sample_rate = 250000`
  with `decimation = 10` for a clean 25 kHz processing rate.
- **Frequency:** P25 Phase 2 channels are typically in:
  - 700 MHz band: 769–775 / 799–805 MHz
  - 800 MHz band: 851–869 MHz
  - 900 MHz band: 935–940 MHz
- **Antenna:** A simple quarter-wave whip cut to your frequency works. For 851 MHz:
  length ≈ 3.5 inches (88 mm).

---

## 8. Understanding P25 Phase 2

P25 Phase 2 uses **TDMA (Time Division Multiple Access)** with 2 timeslots on a
single 12.5 kHz channel. This doubles capacity compared to Phase 1.

### Key Parameters

| Parameter       | Value                                   |
|-----------------|-----------------------------------------|
| Modulation      | H-DQPSK (π/4 DQPSK)                    |
| Symbol rate     | 6,000 symbols/sec                       |
| Data rate       | 12,000 bits/sec (2 bits per symbol)     |
| Channel BW      | 12.5 kHz                                |
| Timeslots       | 2 (alternating voice/signaling)         |
| Superframe      | 3 fragments × 720 dibits = 2160 dibits |

### What the Decoder Outputs

| Message Type              | What It Means                                              |
|---------------------------|------------------------------------------------------------|
| `SYNC ACQUIRED`           | Decoder found the P25P2 sync pattern and locked on         |
| `SYNC LOST`               | Lost sync — signal faded or frequency drifted              |
| `SCRAMBLE DETECTED`       | Auto-detected WACN/System/NAC from network broadcast       |
| `PTT: SRC=xxx GRP=yyy`   | Radio `xxx` pressed transmit on talkgroup `yyy`            |
| `END_PTT: SRC=xxx`       | Radio `xxx` released transmit                              |
| `VOICE-4`                 | 4 IMBE voice frames in this timeslot                       |
| `VOICE-2`                 | 2 IMBE voice frames + encryption sync                      |
| `SACCH-S / SACCH-U`      | Slow Associated Control Channel (system info)              |
| `FACCH-S / FACCH-U`      | Fast Associated Control Channel (call setup)               |
| `NET_STATUS`              | Network Status Broadcast (WACN, System, NAC)               |
| `RFSS_STATUS`             | RF Subsystem Status (site info)                            |
| `ADJACENT`                | Adjacent site broadcast (neighboring sites)                |
| `IDENT_UPDATE`            | Frequency identifier update                                |

---

## 9. Scramble Parameters

P25 Phase 2 uses **LFSR scrambling** to randomize the transmitted data.
Descrambling requires three parameters:

| Parameter | Size    | Description                                      |
|-----------|---------|--------------------------------------------------|
| WACN      | 20 bits | Wide Area Communications Network ID              |
| System    | 12 bits | System ID within the WACN                        |
| NAC       | 12 bits | Network Access Code (identifies the site/network)|

### How to Find Your System's Parameters

**Method 1: Auto-Detection (easiest)**

The decoder listens for Network Status Broadcast messages on the control channel
and automatically extracts WACN/System/NAC. Just run with defaults:

```bash
./p25p2_decoder -f capture.raw -t u8 -v
```

Watch for:
```
*** SCRAMBLE DETECTED: WACN=0xBEE00 SYS=0x1C7 NAC=0x1C1
```

**Method 2: RadioReference.com**

1. Go to https://www.radioreference.com
2. Search for your county/city's trunked radio system
3. Look for the system page → "System Details" section
4. Find: WACN, System ID, and NAC values
5. Use them on the command line:
   ```bash
   ./p25p2_decoder -f capture.raw -t u8 -w 0xBEE00 -s 0x1C7 -n 0x1C1
   ```

**Method 3: Use SDR Trunk or OP25 to identify first**

Run SDR Trunk (the Java app) or OP25 on the control channel to see the
system parameters, then use them here.

### When to Use Manual vs Auto-Detect

| Scenario                                      | Recommendation                  |
|-----------------------------------------------|---------------------------------|
| Recording of a traffic channel only            | Manual (no control info present)|
| Recording includes control channel data        | Auto-detect works               |
| Live RTL-SDR tuned to a traffic channel        | Manual (faster lock)            |
| Live RTL-SDR on a control channel              | Auto-detect works               |
| You know the system parameters already         | Manual (more reliable)          |

---

## 10. Tuning DSP Settings

### PLL Bandwidth (`pll_bandwidth`)

Controls how fast the carrier recovery loop tracks frequency changes.

| Setting | Bandwidth | Best For                                         |
|---------|-----------|--------------------------------------------------|
| 1       | Narrow    | Clean studio recordings, no drift                |
| 2       | Medium-N  | Good recordings with minimal noise               |
| **3**   | **Medium**| **Default — good for most recordings**           |
| 4       | Medium-W  | Live RTL-SDR, mobile signals, some drift         |
| 5       | Wide      | Very noisy signals, large frequency offsets       |

**Rule of thumb:**
- Recordings → use 2 or 3
- Live RTL-SDR → use 3 or 4
- If you see frequent sync losses → try a wider setting

### Symbol Timing Gain (`symbol_timing_gain`)

Controls the Gardner timing error detector's correction strength.

| Value | Effect                                           |
|-------|--------------------------------------------------|
| 0.05  | Very stable, slow to acquire — good for clean signals |
| **0.10** | **Default — balanced acquisition and tracking** |
| 0.15  | Faster acquisition, slightly less stable         |
| 0.20  | Aggressive — use only for very distorted signals |

### AGC Target (`agc_target`)

Normalizes signal amplitude. Default `1.0` is correct for almost all cases.
Only change if your source has unusual amplitude characteristics.

---

## 11. Output & Logging

### Verbosity Levels

| Level | Flag  | Shows                                                  |
|-------|-------|--------------------------------------------------------|
| 0     | `-q`  | Errors only                                            |
| 1     | (default) | Sync status, DUID types, key MAC messages          |
| 2     | `-v`  | All MAC messages, CRC status, PDU details              |
| 3     | `-v -v` | Everything: ISCH decode, fragment details, debug info|

### Log to File

```bash
# Log to file while also showing on screen
./p25p2_decoder -f capture.raw -t u8 -v -o decode.log

# Or in config file:
# [output]
# mode = both
# file = decode.log
```

### Output Format

Each line has the format:
```
[timestamp] [TSn] message
```

Example:
```
14:23:01 [TS1] TS1/1: SACCH-S
14:23:01 [TS1]   NET_STATUS: WACN=0xBEE00 SYS=0x1C7 NAC=0x1C1
14:23:01 [TS2] TS2/2: VOICE-4
14:23:01 [TS2]   PTT: SRC=1234567 GRP=100
```

- `[TS1]` / `[TS2]` = Timeslot 1 or 2
- `TS1/1` = Fragment timeslot 1, TDMA timeslot 1
- Timestamps can be toggled with `timestamps = true/false` in config

---

## 12. RadioReference Lookups

Requires a RadioReference.com **premium** account. Build with `CURL=1`.

### Find P25 Systems Near You

```bash
# Look up systems by zip code
./p25p2_decoder --rr-user myuser --rr-pass mypass --rr-zipcode 76101
```

This queries RadioReference for the county matching your zip, then lists all P25
systems in that county with their system IDs, names, and types.

### List Talkgroups for a System

```bash
# Get all talkgroups for system ID 3069 (Fort Worth)
./p25p2_decoder --rr-user myuser --rr-pass mypass --rr-system 3069

# Filter by keyword
./p25p2_decoder --rr-user myuser --rr-pass mypass --rr-system 3069 --rr-search "fire"
./p25p2_decoder --rr-user myuser --rr-pass mypass --rr-system 3069 --rr-search "police"
```

Output includes talkgroup decimal ID, alpha tag, description, mode (D/E/A), and
category. Results are cached to `rr_tg_<system_id>.csv` for future offline use.

### Config File Credentials

You can store RadioReference credentials in your config file to avoid typing
them every time:

```ini
[radioreference]
username = myuser
password = mypass
system_id = 3069
zipcode = 76101
```

Then just run:
```bash
./p25p2_decoder -c config/ftworth.conf --rr-system 3069
```

### Workflow: Discover → Configure → Listen

```bash
# Step 1: Find systems near you
./p25p2_decoder --rr-user myuser --rr-pass mypass --rr-zipcode 76101

# Step 2: List talkgroups (note the system ID from step 1)
./p25p2_decoder --rr-user myuser --rr-pass mypass --rr-system 3069

# Step 3: Pick talkgroup IDs and start listening
./p25p2_decoder --trunk --control-freq 852737500 -g 1234 -g 5678 --audio
```

---

## 13. Web Control Interface

The web interface provides a browser-based control panel similar to SDR Trunk,
running directly on your Raspberry Pi or Linux machine. Access it from any device
on your local network — phone, tablet, or laptop.

### Requirements

- Linux (uses `fork()` for subprocess management)
- `libmicrohttpd-dev` installed
- Build with `CURL=1 WEB=1`

### Building

```bash
# Install dependencies
sudo apt install libcurl4-openssl-dev libmicrohttpd-dev

# Build with web support
make RTLSDR=1 ALSA=1 CURL=1 WEB=1
```

### Starting the Web Server

```bash
# Start on default port 8080
./p25p2_decoder --web

# Custom port
./p25p2_decoder --web --web-port 9090

# Custom www directory
./p25p2_decoder --web --www-dir /opt/p25/www
```

Then open `http://<device-ip>:8080/` in your browser.

### Web UI Features

**Left Panel — RadioReference & System Discovery:**

1. Enter your RadioReference premium credentials and click **Login**
2. The login box shows a green check mark and your subscription expiry date
3. Enter a zip code and click **Search** to find P25 systems in your area
4. Click a system name to load its talkgroups and sites

**Center Panel — Talkgroup Browser:**

- Talkgroups are organized by category (Fire Dispatch, Law Enforcement, EMS, etc.)
- Click a category header to expand/collapse it
- Use the search box to filter by name, description, or talkgroup ID
- Click a talkgroup row to add it to your selection
- Mode badges: **D** (Digital), **A** (Analog), **M** (Mixed), **T** (TDMA)
- 🔒 icon indicates encrypted talkgroups

**Right Panel — Decoder Control:**

- Selected talkgroups are listed with remove buttons
- Control frequency auto-fills when you select a site
- Click **Start Decoder** to launch the decoder as a subprocess
- Audio plays through the Pi's audio output (ALSA)
- Activity log shows real-time decoder status
- **Command** box shows the equivalent CLI command for reference / scripting

### REST API Endpoints

The web server exposes these JSON API endpoints for programmatic access:

| Method | Endpoint                  | Description                          |
|--------|---------------------------|--------------------------------------|
| POST   | `/api/rr/login`          | Login to RadioReference              |
| POST   | `/api/rr/logout`         | Clear cached credentials             |
| GET    | `/api/rr/zip?code=XXXXX` | Look up county/systems by zip code   |
| GET    | `/api/rr/systems`        | Get systems (after zip lookup)       |
| GET    | `/api/rr/talkgroups?sid=N` | Get talkgroups for system          |
| GET    | `/api/rr/sites?sid=N`    | Get sites/frequencies for system     |
| POST   | `/api/decoder/start`     | Start decoder subprocess             |
| POST   | `/api/decoder/stop`      | Stop decoder subprocess              |
| GET    | `/api/decoder/status`    | Get decoder running status + log     |

### Security Notes

- The web server binds to `0.0.0.0` (all interfaces) — anyone on your network
  can access it. Only run on trusted networks.
- RadioReference credentials are stored in server memory only — they are not
  written to disk unless you enable "Remember credentials" (uses browser
  localStorage, not server-side storage).
- Static file serving includes path traversal protection.

### Headless Raspberry Pi Setup

The web interface is ideal for headless Pi deployments:

```bash
# On the Pi (e.g., via SSH)
./p25p2_decoder --web --web-port 8080 &

# On your phone/laptop, open:
# http://raspberrypi.local:8080/
# or http://<pi-ip-address>:8080/
```

To run at boot, create a systemd service:

```ini
# /etc/systemd/system/p25decoder.service
[Unit]
Description=P25 Phase 2 Decoder Web Interface
After=network.target

[Service]
Type=simple
ExecStart=/usr/local/bin/p25p2_decoder --web --web-port 8080
WorkingDirectory=/opt/p25p2-decoder
Restart=on-failure

[Install]
WantedBy=multi-user.target
```

```bash
sudo systemctl enable p25decoder
sudo systemctl start p25decoder
```

---

## 14. Worked Examples

### Example 1: Record and Decode a Local P25 Phase 2 System

**Step 1 — Identify the system:**
- Visit RadioReference.com, find your city's P25 system
- Note a Phase 2 traffic frequency (e.g., 851.2125 MHz)
- Note WACN, System ID, NAC

**Step 2 — Record with rtl_sdr:**
```bash
# Record 2 minutes (at 250 kHz, that's 30M samples)
rtl_sdr -f 851212500 -s 250000 -g 40 -n 30000000 p25_capture.raw
```

**Step 3 — Decode the recording:**
```bash
# Auto-detect scramble, 250kHz sample rate
./p25p2_decoder -f p25_capture.raw -t u8 -r 250000 -v
```

Or with known parameters + decimation config:
```ini
# my_system.conf
[source]
type = file_u8
file = p25_capture.raw
sample_rate = 250000
decimation = 10

[scramble]
auto_detect = false
wacn = 0xBEE00
system = 0x1C7
nac = 0x1C1

[output]
mode = console
verbosity = 1
timestamps = true
```
```bash
./p25p2_decoder -c my_system.conf
```

### Example 2: Live Decode with RTL-SDR

```ini
# live.conf
[source]
type = rtlsdr
device = 0
frequency = 851212500
sample_rate = 250000
gain = 400
ppm = -2
decimation = 10

[scramble]
auto_detect = false
wacn = 0xBEE00
system = 0x1C7
nac = 0x1C1

[dsp]
pll_bandwidth = 4
symbol_timing_gain = 0.1

[output]
mode = both
file = live_log.txt
timestamps = true
verbosity = 1
```

```bash
./p25p2_decoder -c live.conf
```

### Example 3: Decode a GQRX WAV Recording

GQRX saves baseband recordings as 48 kHz signed 16-bit WAV files.

```bash
./p25p2_decoder -f gqrx_recording.wav -t s16 -r 48000 -v
```

### Example 4: Pipe from rtl_sdr (Linux)

You can pipe `rtl_sdr` output directly into the decoder using a named pipe:

```bash
# Terminal 1: Create a named pipe and run decoder
mkfifo /tmp/p25_pipe
./p25p2_decoder -f /tmp/p25_pipe -t u8 -r 250000 -v \
    -w 0xBEE00 -s 0x1C7 -n 0x1C1

# Terminal 2: Feed rtl_sdr into the pipe
rtl_sdr -f 851212500 -s 250000 -g 40 - > /tmp/p25_pipe
```

### Example 5: Maximum Debug Output

```bash
./p25p2_decoder -f capture.raw -t u8 -r 25000 -v -v -v -o debug.log
```

This shows everything: ISCH Golay decode results, CRC checks, all MAC opcodes,
fragment bit errors, and DUID parsing for every timeslot.

### Example 6: Batch Process Multiple Recordings

```powershell
# PowerShell — decode all .raw files in a folder
Get-ChildItem *.raw | ForEach-Object {
    Write-Host "Decoding: $($_.Name)"
    .\p25p2_decoder.exe -f $_.FullName -t u8 -r 25000 -q `
        -w 0xBEE00 -s 0x1C7 -n 0x1C1 `
        -o "$($_.BaseName)_decoded.log"
}
```

```bash
# Bash — decode all .raw files in a folder
for f in *.raw; do
    echo "Decoding: $f"
    ./p25p2_decoder -f "$f" -t u8 -r 25000 -q \
        -w 0xBEE00 -s 0x1C7 -n 0x1C1 \
        -o "${f%.raw}_decoded.log"
done
```

---

## 15. Troubleshooting

### "No input source specified"

You must provide either `-f <file>` or `-c <config>` with a source configured.

```bash
# Fix:
./p25p2_decoder -f myfile.raw -t u8
```

### "Sample rate must be > 2x symbol rate"

Your sample rate is too low. P25P2 requires at minimum 12,001 Hz (> 2 × 6000).

```bash
# Fix: use at least 25000 Hz
./p25p2_decoder -f capture.raw -t u8 -r 25000
```

### Never gets "SYNC ACQUIRED"

| Possible Cause                    | Fix                                           |
|-----------------------------------|-----------------------------------------------|
| Wrong frequency / empty recording | Verify the recording has a P25P2 signal in it |
| Wrong file type (`-t`)            | Check if your file is u8, s16, or f32         |
| Wrong sample rate (`-r`)          | Must match the rate used during capture        |
| Signal is P25 Phase 1, not Phase 2| This decoder is Phase 2 only                  |
| Signal is DMR/NXDN/other          | This is P25P2-specific                        |
| Very low SNR                      | Try wider PLL: `pll_bandwidth = 5`            |

**How to verify your file has a signal:**

Open it in a tool like **Inspectrum**, **SDR#**, or **Audacity** (import as raw)
and look for the characteristic P25 HDQPSK waveform — it should look like a
~12.5 kHz wide flat-topped signal.

### Frequent "SYNC LOST"

| Possible Cause                    | Fix                                           |
|-----------------------------------|-----------------------------------------------|
| Weak signal / fading              | Use a better antenna or higher gain            |
| RTL-SDR frequency drift           | Set `ppm` correction, use wider PLL (4 or 5)  |
| Sample drops (CPU too slow)       | Close other programs, use `-q` for less output |
| Wrong scramble parameters         | Enable auto-detect or verify WACN/SYS/NAC     |

### "SCRAMBLE DETECTED" but garbled output

The decoder found the network parameters but timeslot data still looks wrong:

1. Verify the WACN/System/NAC values match your expected system
2. The recording might be from a simulcast site with different timing
3. Try with `-v -v` to see CRC check results — many CRC failures means
   the signal quality is too low

### RTL-SDR: "Failed to open device"

- **Windows:** Run Zadig to install WinUSB driver (see Section 7)
- **Linux:** Add udev rules and blacklist the DVB-T driver (see Section 7)
- **All:** Make sure no other program (SDR#, GQRX) is using the dongle

### Build Error: "rtl-sdr.h not found"

You're building with `RTLSDR=1` but don't have the dev library installed:

```bash
# Linux
sudo apt install librtlsdr-dev

# MSYS2
pacman -S mingw-w64-ucrt-x86_64-rtl-sdr
```

### High CPU usage

The decoder is designed to be lightweight but processing 250 kHz of IQ data
does take some CPU. To reduce load:

- Use `decimation` in the config to downsample to 25 kHz
- Use `-q` to minimize console output (printf is slow)
- Log to file instead of console: `-o log.txt` with `mode = file`

---

## 16. Appendix: Protocol Reference

### P25 Phase 2 Superframe Structure

A superframe consists of **3 fragments**. Each fragment contains **720 dibits**
(1440 bits) arranged as:

```
Fragment layout (720 dibits):
┌──────────┬──────────┬──────────┬──────────┬──────────┬──────────┬──────────┬──────────┐
│ I-ISCH1  │   TS1    │ I-ISCH2  │   TS2    │ S-ISCH1  │   TS3    │ S-ISCH2  │   TS4    │
│ 20 dib   │ 160 dib  │ 20 dib   │ 160 dib  │ 20 dib   │ 160 dib  │ 20 dib   │ 160 dib  │
│ (40 bit) │ (320 bit)│ (40 bit) │ (320 bit)│ (40 bit) │ (320 bit)│ (40 bit) │ (320 bit)│
└──────────┴──────────┴──────────┴──────────┴──────────┴──────────┴──────────┴──────────┘
              TDMA 1                TDMA 2                TDMA 1                TDMA 2
```

- **I-ISCH**: Inbound Interleaved Signaling Channel (system info)
- **S-ISCH**: Sync Interleaved Signaling Channel (contains 40-bit sync pattern)
- **TS1–TS4**: Timeslots alternating between TDMA slot 1 and slot 2

### Data Unit IDs (DUIDs)

| DUID   | Encoded | Name            | Content                         |
|--------|---------|-----------------|----------------------------------|
| 0x00   | 0x00    | VOICE-4         | 4 IMBE voice frames              |
| 0x06   | 0x65    | VOICE-2         | 2 IMBE frames + Encryption Sync  |
| 0x03   | 0x39    | SACCH-S         | Scrambled Slow Assoc. Control     |
| 0x0C   | 0xC6    | SACCH-U         | Unscrambled Slow Assoc. Control   |
| 0x09   | 0x9A    | FACCH-S         | Scrambled Fast Assoc. Control     |
| 0x0F   | 0xFF    | FACCH-U         | Unscrambled Fast Assoc. Control   |
| 0x0D   | 0xD1    | LCCH-U          | Unscrambled Link Control          |
| 0x0A   | 0xA3    | DATCH-S         | Scrambled Data Channel            |

### LFSR Scrambling

Generator polynomial: $G(x) = x^{44} + x^{40} + x^{35} + x^{29} + x^{24} + x^{10} + 1$

Seed: `(WACN[19:0] << 24) | (System[11:0] << 12) | NAC[11:0]`

Generates 4320-bit sequence, split into 12 segments of 320 bits each
(one per timeslot across the superframe's 3 fragments × 4 timeslots).

### Sync Pattern

40-bit pattern: `0x575D57F7FF`

As dibits: `01 01 01 11 01 01 11 01 01 01 01 11 11 11 01 11 11 11 11 11`

---

*P25 Phase 2 Decoder v1.0.0 — Built from SDR Trunk source analysis*
*Protocol: TIA-102.BBAC (APCO-25 Phase 2 TDMA)*
