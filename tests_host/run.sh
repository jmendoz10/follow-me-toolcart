#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
test_binary=$(mktemp /tmp/toolcart-tests.XXXXXX)
trap 'rm -f "$test_binary"' EXIT
for test_case in test_camera test_protection test_three_modes test_bypass test_integration; do
  sensor_setting=0
  if [ "$test_case" = test_integration ]; then sensor_setting=1; fi
  flags=(-DTOOLCART_ENABLE_SENSOR_LIMITS="$sensor_setting")
  if [ "$test_case" = test_protection ]; then flags=(); fi
  g++ -std=c++11 -Wall -Wextra -Werror -g -fsanitize=address,undefined \
    "${flags[@]}" \
    -Itests_host/stubs -Iinclude "tests_host/$test_case.cpp" -o "$test_binary"
  ASAN_OPTIONS=detect_leaks=0 "$test_binary"
done
