#!/bin/bash
set -e
cd /mnt/d/gongchuang/407/tests
rm -rf build
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release > /dev/null
cmake --build build 2>&1 | tail -1
./build/core_tests
