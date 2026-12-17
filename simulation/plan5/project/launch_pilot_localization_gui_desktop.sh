#!/usr/bin/env bash
set -euo pipefail

SCRIPT="/opt/ipg/carmaker/linux64-15.1/SimProject_TianmenRace/run_pilot_localization_gui.sh"
UNIT="carmaker-pilot-online-localization-$(date +%s)-$$"
UID_VALUE="$(id -u)"

export PILOT_GUI_MODE="${PILOT_GUI_MODE:-race}"
export PILOT_GUI_TESTRUN="${PILOT_GUI_TESTRUN:-AutoracerRace_UrbanRoute271}"
export PILOT_GUI_COURSE_PATH="${PILOT_GUI_COURSE_PATH:-/opt/ipg/carmaker/linux64-15.1/autoracer_hooke/courses/urbanroad_route271_unlimited}"

SYSTEMD_ARGS=(
    --user
    --quiet
    --collect
    --unit="${UNIT}"
    --setenv="DISPLAY=${DISPLAY:-:0}"
    --setenv="XAUTHORITY=${XAUTHORITY:-/run/user/${UID_VALUE}/gdm/Xauthority}"
    --setenv="XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-/run/user/${UID_VALUE}}"
    --setenv="DBUS_SESSION_BUS_ADDRESS=${DBUS_SESSION_BUS_ADDRESS:-unix:path=/run/user/${UID_VALUE}/bus}"
)

for name in \
    PILOT_GUI_TSTOP_SEC \
    PILOT_GUI_TACCEL \
    PILOT_GUI_STARTUP_TIMEOUT_SEC \
    PILOT_GUI_RUN_ROOT \
    PILOT_GUI_RUNTIME_PROBE_OUTPUT \
    PILOT_GUI_RUNTIME_PROBE_SIM_DURATION_SEC \
    PILOT_GUI_RUNTIME_PROBE_WALL_TIMEOUT_SEC \
    PILOT_GUI_RUNTIME_PROBE_COMPACT \
    PILOT_GUI_RACE_DIAGNOSTIC_TRACE \
    PILOT_GUI_RACE_MAX_SPEED_MPS \
    PILOT_GUI_MAP_PATH \
    PILOT_GUI_MODE \
    PILOT_GUI_TESTRUN \
    PILOT_GUI_COURSE_PATH \
    PILOT_GUI_VEHICLE_INFO_PARAM_FILE \
    ROS_DOMAIN_ID
do
    if [[ -n "${!name:-}" ]]; then
        SYSTEMD_ARGS+=( --setenv="${name}=${!name}" )
    fi
done

exec systemd-run "${SYSTEMD_ARGS[@]}" "${SCRIPT}"
