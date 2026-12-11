#!/bin/bash
# Copy the ArduPilot port out of the ardupilot clone into ardupilot-port/, so
# this repo carries the port without all of ArduPilot: the board folders,
# their bootloaders, and a patch of the edits to ArduPilot's own files.
# Run it before committing whenever the port changes.
set -e
GFG=$(cd "$(dirname "$0")/.." && pwd)
AP=$GFG/ardupilot
OUT=$GFG/ardupilot-port

rm -rf "$OUT/hwdef" "$OUT/bootloaders"
mkdir -p "$OUT/hwdef" "$OUT/bootloaders"
for board in WeActH723 WeActH723-ExtFlash WeActH743; do
    cp -r "$AP/libraries/AP_HAL_ChibiOS/hwdef/$board" "$OUT/hwdef/"
    cp "$AP/Tools/bootloaders/${board}_bl.bin" "$AP/Tools/bootloaders/${board}_bl.hex" "$OUT/bootloaders/"
done
git -C "$AP" diff --ignore-submodules=all HEAD > "$OUT/ardupilot-core.patch"
# Include the merged backend even when it is still untracked in the clone.
for file in libraries/AP_InertialSensor/AP_InertialSensor_Merged.{cpp,h}; do
    if [ -f "$AP/$file" ] && ! git -C "$AP" ls-files --error-unmatch "$file" >/dev/null 2>&1; then
        git -C "$AP" diff --no-index -- /dev/null "$file" >> "$OUT/ardupilot-core.patch" || [ "$?" -eq 1 ]
    fi
done
git -C "$AP" rev-parse HEAD > "$OUT/ARDUPILOT_COMMIT"
echo "ardupilot-port/ updated from ArduPilot $(cut -c1-7 "$OUT/ARDUPILOT_COMMIT")"
