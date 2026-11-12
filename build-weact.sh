#!/bin/bash
# Build ArduPilot for the WeAct H723 board from Cygwin.
# usage: build-weact.sh [check|bootloader|copter|all]
set -e

export PATH="/cygdrive/c/Program Files (x86)/GNU Arm Embedded Toolchain/10 2020-q4-major/bin:$HOME/.local/bin:$PATH"
# override with e.g. BOARD=WeActH723-ExtFlash
BOARD=${BOARD:-WeActH723}
cd /cygdrive/c/Users/abhih/Downloads/gfg/ardupilot

case "${1:-all}" in
    check)
        arm-none-eabi-gcc --version | head -1
        python3 --version
        git rev-parse --short HEAD
        echo "git status lines: $(git status --porcelain | wc -l)"
        ;;
    bootloader)
        ./Tools/scripts/build_bootloaders.py $BOARD
        ls -l Tools/bootloaders/${BOARD}_bl.*
        ;;
    copter)
        ./waf configure --board $BOARD
        ./waf copter
        ls -l build/$BOARD/bin/
        ;;
    upload)
        # COMn is /dev/ttyS(n-1) in Cygwin, default COM6
        python3 Tools/scripts/uploader.py --port "${2:-/dev/ttyS5}" build/$BOARD/bin/arducopter.apj
        ;;
    all)
        "$0" bootloader
        "$0" copter
        ;;
esac
