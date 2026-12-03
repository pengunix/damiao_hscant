#!/bin/bash
set -e

LATENCY_MS="${1:-1}"
FOUND=0

# Set FTDI USB-to-RS485 latency_timer to 1 ms via usb-serial sysfs
for lt_file in /sys/bus/usb-serial/devices/ttyUSB*/latency_timer; do
  if [ -e "$lt_file" ]; then
    FOUND=1
    dev_name=$(basename "$(dirname "$lt_file")")
    echo "$LATENCY_MS" | sudo tee "$lt_file" >/dev/null
    actual=$(cat "$lt_file")
    echo "[setup_serial] $dev_name latency_timer set to ${actual} ms ($lt_file)"
  fi
done

# Fallback check via /sys/class/tty for non-bus-symlink layouts
if [ "$FOUND" -eq 0 ]; then
  for lt_file in /sys/class/tty/ttyUSB*/device/latency_timer; do
    if [ -e "$lt_file" ]; then
      FOUND=1
      dev_name=$(basename "$(dirname "$(dirname "$lt_file")")")
      echo "$LATENCY_MS" | sudo tee "$lt_file" >/dev/null
      actual=$(cat "$lt_file")
      echo "[setup_serial] $dev_name latency_timer set to ${actual} ms ($lt_file)"
    fi
  done
fi

# Optionally apply setserial low_latency if available
if command -v setserial >/dev/null 2>&1; then
  for dev in /dev/ttyUSB*; do
    if [ -e "$dev" ]; then
      sudo setserial "$dev" low_latency 2>/dev/null || true
    fi
  done
fi

if [ "$FOUND" -eq 0 ]; then
  echo "[setup_serial] No FTDI latency_timer sysfs entries found under /sys/bus/usb-serial/devices/ttyUSB*"
fi
