@echo off
REM P25 Phase 2 Decoder - Windows build script
REM Requires GCC (MinGW/MSYS2) or cl.exe (MSVC)
REM
REM Usage:
REM   build.bat          - Build with GCC (default)
REM   build.bat msvc     - Build with MSVC
REM   build.bat clean    - Remove build artifacts

setlocal

set SRC=src\main.c src\config.c src\dsp.c src\c4fm_demod.c src\p25p1_tsbk.c src\p25p2_framer.c src\p25p2_decode.c src\error_correct.c src\trunking.c src\imbe_vocoder.c src\audio_out.c src\radioreference.c src\webserver.c src\source.c src\output.c src\bluetooth.c src\fft.c
set TARGET=p25p2_decoder.exe

if "%1"=="clean" (
    echo Cleaning...
    del /Q src\*.o 2>nul
    del /Q %TARGET% 2>nul
    echo Done.
    goto :eof
)

if "%1"=="msvc" (
    echo Building with MSVC...
    cl /O2 /W3 /Fe:%TARGET% %SRC% /link /DEFAULTLIB:libcmt.lib
) else (
    echo Building with GCC...
    gcc -std=c99 -Wall -Wextra -O2 -o %TARGET% %SRC% -lm
)

if %ERRORLEVEL% equ 0 (
    echo Build successful: %TARGET%
) else (
    echo Build FAILED
    exit /b 1
)
