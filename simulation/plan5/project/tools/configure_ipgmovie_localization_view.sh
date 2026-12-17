#!/usr/bin/env bash
set -euo pipefail

WAIT_TIMEOUT_SEC="${1:-90}"
deadline=$((SECONDS + WAIT_TIMEOUT_SEC))
movie_configured=0
sensor_window_hidden=0

while ((SECONDS < deadline)); do
    if ((movie_configured == 0)); then
        interps="$(printf 'wm withdraw .\nputs [winfo interps]\nexit\n' | wish 2>/dev/null || true)"
        if rg -qw 'IPG-MOVIE' <<<"${interps}"; then
            if state="$(wish 2>/dev/null <<'TCL'
wm withdraw .
if {[catch {send IPG-MOVIE {
    if {[info exists GUI(ShowGPUSensors)] && $GUI(ShowGPUSensors)} {
        .view0.mbar.view.m.show invoke 5
    }
    if {[info exists View(RayTracingSensors.HideScene)]} {
        set View(RayTracingSensors.HideScene) 0
    }
    ClearPointCloudVis
    update idletasks
    list $GUI(ShowGPUSensors) $View(RayTracingSensors.HideScene)
}} state]} {
    exit 1
}
puts $state
exit
TCL
)"; then
                if [[ "${state}" == "0 0" ]]; then
                    movie_configured=1
                    echo "ipgmovie_native_gpu_overlay=disabled"
                fi
            fi
        fi
    fi

    if ((sensor_window_hidden == 0)); then
        mapfile -t sensor_windows < <(xdotool search --name '^GPUSensor - ' 2>/dev/null || true)
        if ((${#sensor_windows[@]} > 0)); then
            for window in "${sensor_windows[@]}"; do
                xdotool windowminimize "${window}" >/dev/null 2>&1 || true
            done
            sensor_window_hidden=1
            echo "legacy_gpusensor_status_window=minimized"
        fi
    fi

    if ((movie_configured == 1 && sensor_window_hidden == 1)); then
        exit 0
    fi
    sleep 1
done

echo "view helper timeout: movie_configured=${movie_configured} sensor_window_hidden=${sensor_window_hidden}" >&2
exit 1
