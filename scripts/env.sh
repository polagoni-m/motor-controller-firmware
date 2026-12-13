#!/usr/bin/env bash
# Local convenience: activate a Zephyr workspace (default ~/zephyrproject).
# CI sets up its own workspace with west.yml instead.
ZEPHYR_WS="${ZEPHYR_WS:-$HOME/zephyrproject}"
if [ -f "$ZEPHYR_WS/.venv/bin/activate" ]; then
  # shellcheck disable=SC1091
  source "$ZEPHYR_WS/.venv/bin/activate"
fi
export ZEPHYR_BASE="${ZEPHYR_BASE:-$ZEPHYR_WS/zephyr}"
