#!/usr/bin/env bash
# Builds and runs the host tests with any C++17 compiler (g++/clang++), or with Zig's bundled clang
# through uv when neither is installed:  bash tests/run_host_tests.sh
set -e
here="$(cd "$(dirname "$0")" && pwd)"
src="$here/../STARFORGE/src"
out="$here/host/test_logic"
files="$here/host/test_logic.cpp $src/fusion/attitude_filter.cpp $src/control/pid.cpp $src/control/leveling_ik.cpp $src/control/stabilizer.cpp"
flags="-std=c++17 -O1 -Wall -Wextra -Werror -D_USE_MATH_DEFINES"
if command -v g++ >/dev/null; then CXX="g++"
elif command -v clang++ >/dev/null; then CXX="clang++"
else CXX="uv run --no-project --with ziglang python -m ziglang c++"; fi
$CXX $flags $files -o "$out" && "$out"
