# P25 Phase 2 TDMA Decoder - Makefile
#
# Build:
#   make                    - Build without RTL-SDR support (file input only)
#   make RTLSDR=1           - Build with RTL-SDR support
#   make RTLSDR=1 ALSA=1    - Build with RTL-SDR + live audio output
#   make RTLSDR=1 ALSA=1 CURL=1 - Full build with RadioReference lookup
#   make RTLSDR=1 ALSA=1 CURL=1 WEB=1 - Full build with web interface
#   make RTLSDR=1 ALSA=1 CURL=1 WEB=1 BT=1 - Full build with Bluetooth audio
#   make DEBUG=1             - Build with debug symbols
#   make clean               - Remove build artifacts
#
# Dependencies:
#   - GCC or Clang with C99 support
#   - libm (math library, linked by default)
#   - librtlsdr (optional, for live SDR capture)
#   - libasound2-dev (optional, for ALSA audio output)
#   - libcurl4-openssl-dev (optional, for RadioReference API)
#   - libmicrohttpd-dev (optional, for web interface)
#
# Cross-compile for ARM:
#   make CC=aarch64-linux-gnu-gcc RTLSDR=1 ALSA=1

CC ?= gcc
CFLAGS = -std=c99 -D_POSIX_C_SOURCE=200809L -D_DEFAULT_SOURCE -Wall -Wextra -Wpedantic -O2
LDFLAGS = -lm -lrt

# Source files
SRC_DIR = src
SRCS = $(SRC_DIR)/main.c \
       $(SRC_DIR)/config.c \
       $(SRC_DIR)/dsp.c \
       $(SRC_DIR)/c4fm_demod.c \
       $(SRC_DIR)/p25p1_tsbk.c \
       $(SRC_DIR)/p25p2_framer.c \
       $(SRC_DIR)/p25p2_decode.c \
       $(SRC_DIR)/error_correct.c \
       $(SRC_DIR)/trunking.c \
       $(SRC_DIR)/imbe_vocoder.c \
       $(SRC_DIR)/audio_out.c \
       $(SRC_DIR)/radioreference.c \
       $(SRC_DIR)/webserver.c \
       $(SRC_DIR)/source.c \
       $(SRC_DIR)/output.c \
       $(SRC_DIR)/bluetooth.c \
       $(SRC_DIR)/fft.c

OBJS = $(SRCS:.c=.o)
TARGET = p25p2_decoder

# RTL-SDR support (optional)
ifdef RTLSDR
    CFLAGS += -DUSE_RTLSDR
    LDFLAGS += -lrtlsdr -lusb-1.0
endif

# ALSA audio support (optional, for live audio output)
ifdef ALSA
    CFLAGS += -DUSE_ALSA
    LDFLAGS += -lasound
endif

# libcurl support (optional, for RadioReference API)
ifdef CURL
    CFLAGS += -DUSE_CURL
    LDFLAGS += -lcurl
endif

# Web interface support (optional, requires libmicrohttpd)
ifdef WEB
    CFLAGS += -DUSE_WEB
    LDFLAGS += -lmicrohttpd -lpthread
endif

# Bluetooth audio support (optional, requires bluez)
ifdef BT
    CFLAGS += -DUSE_BT
endif

# Debug build
ifdef DEBUG
    CFLAGS += -g -O0 -DDEBUG
else
    CFLAGS += -DNDEBUG
endif

# Platform detection
ifeq ($(OS),Windows_NT)
    TARGET := $(TARGET).exe
    # MinGW / MSYS2
    LDFLAGS += -lws2_32
endif

.PHONY: all clean install test_signal

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(OBJS) -o $@ $(LDFLAGS)
	@echo "Build complete: $(TARGET)"

# Diagnostic test tool — builds standalone from test_signal.c only
TEST_CFLAGS = -std=c99 -D_POSIX_C_SOURCE=200809L -D_DEFAULT_SOURCE -Wall -O2
TEST_LDFLAGS = -lm
ifdef RTLSDR
    TEST_CFLAGS += -DUSE_RTLSDR
    TEST_LDFLAGS += -lrtlsdr -lusb-1.0
endif
test_signal: $(SRC_DIR)/test_signal.c
	$(CC) $(TEST_CFLAGS) -o $@ $< $(TEST_LDFLAGS)
	@echo "Build complete: test_signal"

$(SRC_DIR)/%.o: $(SRC_DIR)/%.c
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(OBJS) $(TARGET) test_signal
	@echo "Clean complete"

install: $(TARGET)
	install -m 755 $(TARGET) /usr/local/bin/
	install -m 644 config/p25p2.conf /etc/p25p2/p25p2.conf.example
	@echo "Installed to /usr/local/bin/$(TARGET)"

# Header dependencies
$(SRC_DIR)/main.o: $(SRC_DIR)/p25p2_types.h $(SRC_DIR)/config.h $(SRC_DIR)/dsp.h \
                   $(SRC_DIR)/c4fm_demod.h $(SRC_DIR)/p25p2_framer.h $(SRC_DIR)/p25p2_decode.h \
                   $(SRC_DIR)/source.h $(SRC_DIR)/output.h $(SRC_DIR)/trunking.h \
                   $(SRC_DIR)/imbe_vocoder.h $(SRC_DIR)/audio_out.h $(SRC_DIR)/radioreference.h \
                   $(SRC_DIR)/webserver.h
$(SRC_DIR)/radioreference.o: $(SRC_DIR)/radioreference.h
$(SRC_DIR)/webserver.o: $(SRC_DIR)/webserver.h $(SRC_DIR)/radioreference.h
$(SRC_DIR)/config.o: $(SRC_DIR)/config.h $(SRC_DIR)/p25p2_types.h
$(SRC_DIR)/dsp.o: $(SRC_DIR)/dsp.h $(SRC_DIR)/p25p2_types.h
$(SRC_DIR)/c4fm_demod.o: $(SRC_DIR)/c4fm_demod.h $(SRC_DIR)/p25p2_types.h
$(SRC_DIR)/p25p1_tsbk.o: $(SRC_DIR)/p25p1_tsbk.h $(SRC_DIR)/p25p2_types.h
$(SRC_DIR)/p25p2_framer.o: $(SRC_DIR)/p25p2_framer.h $(SRC_DIR)/p25p2_types.h
$(SRC_DIR)/p25p2_decode.o: $(SRC_DIR)/p25p2_decode.h $(SRC_DIR)/p25p2_framer.h $(SRC_DIR)/p25p2_types.h
$(SRC_DIR)/error_correct.o: $(SRC_DIR)/error_correct.h
$(SRC_DIR)/trunking.o: $(SRC_DIR)/trunking.h $(SRC_DIR)/p25p2_types.h $(SRC_DIR)/p25p1_tsbk.h
$(SRC_DIR)/imbe_vocoder.o: $(SRC_DIR)/imbe_vocoder.h
$(SRC_DIR)/audio_out.o: $(SRC_DIR)/audio_out.h
$(SRC_DIR)/source.o: $(SRC_DIR)/source.h $(SRC_DIR)/config.h $(SRC_DIR)/p25p2_types.h
$(SRC_DIR)/output.o: $(SRC_DIR)/output.h $(SRC_DIR)/config.h
