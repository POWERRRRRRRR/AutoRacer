#!/usr/bin/env bash
set -euo pipefail

ROOT="/opt/ipg/carmaker/linux64-15.1"
SOURCE="${ROOT}/SimProject_TianmenRace/tools/validate_fixed_course_roadeval.cpp"
BINARY="/tmp/validate_fixed_course_roadeval"
ROAD="${1:-${ROOT}/Data/Road/Examples/Synthetic/Scenario/UrbanRoad_RuralRoad_Expressway.rd5}"
COURSE="${2:-${ROOT}/autoracer_hooke/courses/urbanroad_route271_unlimited/course.csv}"
EXTENTS="${3:-}"

/usr/bin/g++ -std=c++17 -O2 -Wall -Wextra -Werror \
    -I"${ROOT}/include" \
    "${SOURCE}" \
    "${ROOT}/lib/libipgroad.a" \
    "${ROOT}/lib/libcarmaker.a" \
    "${ROOT}/lib/libz.a" \
    "${ROOT}/lib/liburiparser.a" \
    -lpthread -ldl -lusb-1.0 -lm -lrt \
    -o "${BINARY}"

if [[ -n "${EXTENTS}" ]]; then
    exec "${BINARY}" "${ROAD}" "${COURSE}" "${EXTENTS}"
fi
exec "${BINARY}" "${ROAD}" "${COURSE}"
