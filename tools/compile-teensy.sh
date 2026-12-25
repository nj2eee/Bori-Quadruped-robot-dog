#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
exec "${ARDUINO_CLI:-arduino-cli}" compile --fqbn teensy:avr:teensy40 \
  --libraries hardware/pavlov/arduino/libraries firmware/bori_body
