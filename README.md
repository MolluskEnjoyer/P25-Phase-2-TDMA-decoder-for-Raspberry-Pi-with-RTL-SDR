# P25 Phase 2 TDMA Decoder

A lightweight, no-GUI, command-line decoder for **APCO-25 Phase 2** (TIA-102.BBAC) HDQPSK trunked radio communications, written in pure C.

## Features

- **Full HDQPSK demodulation pipeline**: FIR baseband filter → AGC → Costas Loop PLL → Gardner symbol timing → Differential QPSK decoding
- **P25 Phase 2 TDMA framing**: 40-bit sync detection, 720-dibit superframe assembly, dual timeslot support
- **LFSR descrambling**: Automatic scramble parameter detection from Network Status Broadcast, or manual WACN/System/NAC configuration
- **MAC message decoding**: Push-to-talk, group voice grants, network status, RFSS status, adjacent status, and more
- **Multiple input sources**: Raw IQ files (u8/s16/f32), WAV baseband recordings, optional RTL-SDR live capture
- **Error correction**: Golay (23,12)/(24,12), CRC-16/12/9, Hamming (15,11), Reed-Solomon RS(63,35,29), Trellis 1/2 rate
- **Trunking mode**: Monitor P25 Phase 1 control channel, follow channel grants for target talkgroups, automatically retune to traffic channels
- **IMBE voice decoding**: Decode IMBE voice codewords from VOICE-4 and VOICE-2 timeslots using Multi-Band Excitation (MBE) synthesis
- **Live audio output**: Real-time PCM audio playback via ALSA (Linux/Raspberry Pi 3.5mm aux jack or HDMI)
- **Talkgroup filtering**: Follow specific talkgroups or scan all traffic
- **RadioReference.com lookup**: Search for P25 systems and talkgroups by zip code using RadioReference premium API
- **Web control interface**: Browser-based UI for RadioReference lookup, talkgroup browsing, and decoder control via libmicrohttpd
- **Configuration**: INI-style config files or command-line arguments
- **Cross-platform**: Linux, Windows (MinGW/MSYS2), macOS, ARM (aarch64)

## Building

### Requirements

- C99 compiler (GCC, Clang, or MinGW)
- `make`
- `libm` (standard math library)
- `librtlsdr` + `libusb-1.0` (optional, for RTL-SDR live capture)
- `libasound2-dev` (optional, for ALSA audio output on Linux)
- `libcurl4-openssl-dev` (optional, for RadioReference.com API lookups)
- `libmicrohttpd-dev` (optional, for web control interface)

### Basic Build (file input only)

```bash
make
```

### With RTL-SDR Support

```bash
make RTLSDR=1
```

### With RTL-SDR + Live Audio Output

```bash
make RTLSDR=1 ALSA=1
```

### Full Build (RTL-SDR + Audio + RadioReference)

```bash
make RTLSDR=1 ALSA=1 CURL=1
```

### Full Build with Web Interface

```bash
make RTLSDR=1 ALSA=1 CURL=1 WEB=1
```

### Debug Build

```bash
make DEBUG=1
```

### Cross-Compile for ARM (aarch64)

```bash
make CC=aarch64-linux-gnu-gcc
```

### Windows (MSYS2/MinGW)

```bash
make CC=gcc
```

## Usage

### From Configuration File

```bash
./p25p2_decoder -c config/p25p2.conf
```

### From IQ Recording File

```bash
# Unsigned 8-bit IQ (rtl_sdr raw format)
./p25p2_decoder -f capture.raw -t u8 -r 25000

# Signed 16-bit IQ / WAV baseband
./p25p2_decoder -f baseband.wav -t s16

# With known scramble parameters
./p25p2_decoder -f baseband.wav -t s16 -w 0xBEE00 -s 0x1C7 -n 0x1C1

# Verbose output with logging
./p25p2_decoder -f capture.raw -t u8 -r 25000 -v -v -o decode.log
```

### Command-Line Options

| Option | Description |
|--------|-------------|
| `-c, --config <file>` | Load configuration from file |
| `-f, --file <file>` | Input IQ file path |
| `-t, --type <type>` | File type: `u8`, `s16`, `f32` |
| `-r, --rate <Hz>` | Sample rate (default: 25000) |
| `-w, --wacn <hex>` | WACN for descrambling |
| `-s, --system <hex>` | System ID for descrambling |
| `-n, --nac <hex>` | NAC for descrambling |
| `-v, --verbose` | Increase verbosity (repeat for more) |
| `-q, --quiet` | Minimal output |
| `-o, --output <file>` | Log output to file |
| `--no-auto-scramble` | Disable automatic scramble detection |
| `--trunk` | Enable trunking mode |
| `--control-freq <Hz>` | Control channel frequency (Hz) |
| `-g, --tg <ID>` | Talkgroup to follow (repeatable) |
| `--follow-all` | Follow all talkgroups |
| `--audio` | Enable live ALSA audio output |
| `--audio-device <name>` | ALSA device (default: `default`) |
| `--volume <0-100>` | Audio volume (default: 80) |
| `--rr-user <name>` | RadioReference username |
| `--rr-pass <pass>` | RadioReference password |
| `--rr-zipcode <zip>` | Look up P25 systems near zip code |
| `--rr-system <ID>` | Look up talkgroups for system ID |
| `--rr-search <term>` | Filter talkgroups by keyword |
| `--web` | Start web control interface instead of CLI |
| `--web-port <port>` | Web server port (default: 8080) |
| `--www-dir <path>` | Path to web UI files (default: `./www`) |

### Trunking Mode with Live Audio (Raspberry Pi)

```bash
# Install dependencies (Debian/Ubuntu/RPi OS)
sudo apt install build-essential librtlsdr-dev libasound2-dev

# Build
make RTLSDR=1 ALSA=1

# Follow talkgroup 1234 with audio output
./p25p2_decoder --trunk --control-freq 851000000 -g 1234 --audio

# Follow multiple talkgroups
./p25p2_decoder --trunk --control-freq 851000000 -g 1234 -g 5678 --audio -v

# Scanner mode (all talkgroups)
./p25p2_decoder --trunk --control-freq 851000000 --follow-all --audio
```

### RadioReference Lookups

```bash
# Install libcurl dependency
sudo apt install libcurl4-openssl-dev

# Build with RadioReference support
make RTLSDR=1 ALSA=1 CURL=1

# Find P25 systems near a zip code
./p25p2_decoder --rr-user myuser --rr-pass mypass --rr-zipcode 76101

# List talkgroups for a specific system
./p25p2_decoder --rr-user myuser --rr-pass mypass --rr-system 3069

# Search talkgroups by keyword
./p25p2_decoder --rr-user myuser --rr-pass mypass --rr-system 3069 --rr-search "fire"
```

Results are cached locally to `rr_tg_<system_id>.csv` so subsequent lookups are instant.

### Web Control Interface

```bash
# Install dependencies
sudo apt install libcurl4-openssl-dev libmicrohttpd-dev

# Build with web support
make RTLSDR=1 ALSA=1 CURL=1 WEB=1

# Start web interface on port 8080
./p25p2_decoder --web

# Custom port
./p25p2_decoder --web --web-port 9090
```

Open `http://<device-ip>:8080/` in any browser. The web UI provides:

- **RadioReference login** with credential validation and expiry display
- **System discovery** by zip code with automatic county lookup
- **Talkgroup browser** organized by category with search/filter
- **Site/frequency browser** with control channel auto-fill
- **Decoder control** — start/stop the decoder from the browser
- **Activity log** with real-time status updates
- **Command generator** showing the equivalent CLI command

## Configuration File

See [config/p25p2.conf](config/p25p2.conf) for a fully documented example.

```ini
[source]
type = file_s16
file = recording.wav
sample_rate = 25000

[scramble]
auto_detect = true
# wacn = 0xBEE00
# system = 0x1C7
# nac = 0x1C1

[dsp]
symbol_rate = 6000
pll_bandwidth = 3

[output]
mode = console
verbosity = 1
timestamps = true
```

## Architecture

```
IQ Samples ──→ FIR Lowpass ──→ AGC ──→ Costas Loop PLL ──→ Interpolating Buffer
                                                                    │
                                                          Gardner TED + DQPSK
                                                                    │
                                                              Dibit Stream
                                                                    │
                                                     ┌──────────────┴──────────────┐
                                                     │    Sync Pattern Detector     │
                                                     │  (40-bit, hamming distance)  │
                                                     └──────────────┬──────────────┘
                                                                    │
                                                     ┌──────────────┴──────────────┐
                                                     │  Superframe Fragment (720d)  │
                                                     │  I1+TS1+I2+TS2+S1+TS3+S2+TS4│
                                                     └──────────────┬──────────────┘
                                                                    │
                                                     ┌──────────────┴──────────────┐
                                                     │      LFSR Descramble        │
                                                     │  (WACN/System/NAC → 44-bit) │
                                                     └──────────────┬──────────────┘
                                                                    │
                                                     ┌──────────────┴──────────────┐
                                                     │     Timeslot Parser          │
                                                     │  DUID → Voice/SACCH/FACCH    │
                                                     └──────────────┬──────────────┘
                                                                    │
                                                  ┌─────────────────┼─────────────────┐
                                                  │                 │                 │
                                             Voice Frames     MAC Messages       Data (DATCH)
                                           (IMBE/AMBE+2)    (PTT, grants,     (Motorola APX)
                                                              net status)
```

## Protocol Reference

| Parameter | Value |
|-----------|-------|
| Modulation | HDQPSK (π/4 DQPSK) |
| Symbol Rate | 6,000 symbols/sec |
| Bit Rate | 12,000 bps |
| Channel Bandwidth | 12.5 kHz |
| Timeslots | 2 (TDMA) |
| Superframe Fragment | 720 dibits = 1,440 bits |
| Timeslot Size | 160 dibits = 320 bits |
| ISCH Size | 20 dibits = 40 bits |
| Sync Pattern | `0x575D57F7FF` (40-bit) |
| Scrambling | 44-bit LFSR, polynomial x⁴⁴+x⁴⁰+x³⁵+x²⁹+x²⁴+x¹⁰+1 |

### Data Unit IDs (DUID)

| DUID | Value | Description |
|------|-------|-------------|
| VOICE-4 | 0x00 | 4 IMBE voice frames |
| VOICE-2 | 0x65 | 2 IMBE voice frames + ESS |
| SACCH-S | 0x39 | Scrambled Slow Associated Control |
| FACCH-S | 0x9A | Scrambled Fast Associated Control |
| SACCH-U | 0xC6 | Unscrambled SACCH |
| FACCH-U | 0xFF | Unscrambled FACCH |
| LCCH-U | 0xD1 | Unscrambled Logical Link Control |
| DATCH-S | 0xA3 | Scrambled Data (Motorola) |

## Source Files

| File | Lines | Description |
|------|-------|-------------|
| `p25p2_types.h` | ~180 | Common types, protocol constants, utility functions |
| `config.c/h` | ~200 | INI-style configuration file parser |
| `dsp.c/h` | ~380 | FIR filter, AGC, Costas PLL, Gardner demod |
| `p25p2_framer.c/h` | ~350 | Sync detection, superframe assembly, LFSR scramble |
| `p25p2_decode.c/h` | ~350 | Timeslot parsing, MAC message decode |
| `error_correct.c/h` | ~280 | Golay, CRC, Reed-Solomon, Hamming, Trellis |
| `source.c/h` | ~250 | IQ file reader, RTL-SDR input |
| `radioreference.c/h` | ~500 | RadioReference.com SOAP API client |
| `webserver.c/h` | ~580 | Embedded web server (libmicrohttpd) + REST API |
| `output.c/h` | ~80 | Message formatting and file logging |
| `main.c` | ~300 | CLI, processing loop, signal handling |
| **Total** | **~3,230** | |

## Recording IQ Data

### Using rtl_sdr

```bash
# Record raw IQ at 250kHz, tune to P25 frequency
rtl_sdr -f 851000000 -s 250000 -g 40 capture.raw
```

### Using SDR# / GQRX

Export baseband IQ as WAV (signed 16-bit), then:
```bash
./p25p2_decoder -f baseband.wav -t s16
```

## Extending

### Adding Voice Decoding

The decoder identifies voice frames (VOICE-4 and VOICE-2 DUIDs) and extracts the IMBE-encoded voice data. To decode audio, integrate with [mbelib](https://github.com/szechyjs/mbelib):

1. Extract 88-bit IMBE voice frames from voice timeslots
2. Pass to `mbe_processImbe4400Dataf()` for PCM output
3. Write PCM to file or audio device

### RTL-SDR Live Decoding

Build with `make RTLSDR=1` and configure:

```ini
[source]
type = rtlsdr
device = 0
frequency = 851000000
sample_rate = 250000
gain = 400
decimation = 10
```

## License

This is a clean-room implementation based on the public APCO-25 / TIA-102 standard.
DSP algorithms (Costas loop, Gardner TED) are standard textbook implementations.
