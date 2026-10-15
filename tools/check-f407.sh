#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
cmake -S 407/tests -B .local/build-f407-host -DENABLE_SANITIZERS=ON -DCMAKE_BUILD_TYPE=Debug
cmake --build .local/build-f407-host --parallel 2
ctest --test-dir .local/build-f407-host --output-on-failure
