#!/usr/bin/env bash
# Host test runner: everything here runs on the development PC with a host gcc
# and Python, no board, programmer or CI service needed.
#   bash tests/run_tests.sh
set -euo pipefail
cd "$(dirname "$0")/.."

mkdir -p tests/build
COMMON_SRC="common/eps_logic.c common/abs_logic.c common/airbag_logic.c"

echo "=== Running Common Logic Tests ==="
gcc -std=c11 -Wall -Wextra -Icommon tests/test_common.c $COMMON_SRC -o tests/build/test_common
./tests/build/test_common

echo "=== Running CAN RX Table Tests ==="
gcc -std=c11 -Wall -Wextra -Werror -Icommon tests/test_can_rx_table.c common/can_rx_table.c -o tests/build/test_can_rx_table
./tests/build/test_can_rx_table

echo "=== Running Drive Math Tests ==="
gcc -std=c11 -Wall -Wextra -Werror -Icommon tests/test_drive_math.c common/abs_logic.c -o tests/build/test_drive_math
./tests/build/test_drive_math

echo "=== Running EPS Mode Tests ==="
gcc -std=c11 -Wall -Wextra -Werror -Icommon tests/test_eps_mode.c common/eps_mode.c common/eps_logic.c -o tests/build/test_eps_mode
./tests/build/test_eps_mode

echo "=== Running Wheel Speed Tests ==="
gcc -std=c11 -Wall -Wextra -Werror -Icommon tests/test_wheel_speed.c common/wheel_speed.c -o tests/build/test_wheel_speed
./tests/build/test_wheel_speed

echo "=== Running ABS Wheel Speed Simulation ==="
gcc -std=c11 -Wall -Wextra -Werror -Icommon tests/test_abs_sim.c common/abs_logic.c common/wheel_speed.c -o tests/build/test_abs_sim
./tests/build/test_abs_sim

echo "=== Running Airbag State Tests ==="
gcc -std=c11 -Wall -Wextra -Werror -Icommon tests/test_airbag_state.c common/airbag_state.c common/airbag_logic.c -o tests/build/test_airbag_state
./tests/build/test_airbag_state

echo "=== Running Flash Script Tests (Python) ==="
PYTHON="${PYTHON:-$(command -v python || command -v python3)}"
"$PYTHON" -m unittest -v tests/test_flash_uart.py
