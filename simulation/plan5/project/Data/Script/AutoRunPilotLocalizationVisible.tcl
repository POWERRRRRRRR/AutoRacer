set AutoRunPilotLocalization_TestRun "AutoracerCollection_UrbanRoad"
if {[info exists env(CM_DESKTOP_TESTRUN)] && $env(CM_DESKTOP_TESTRUN) ne ""} {
    set AutoRunPilotLocalization_TestRun $env(CM_DESKTOP_TESTRUN)
}
set AutoRunPilotLocalization_DeferStart 0
if {[info exists env(CM_RC_GUI_START_GATE)] && $env(CM_RC_GUI_START_GATE) eq "1"} {
    set AutoRunPilotLocalization_DeferStart 1
}

proc AutoRunPilotLocalization_Log {msg} {
    Log "* AutoRunPilotLocalizationVisible: $msg"
    puts "AutoRunPilotLocalizationVisible: $msg"
}

proc AutoRunPilotLocalization_ResetMovieWindows {} {
    # The IPGMovie main window already contains the live 3D view. Remove only
    # persisted secondary view windows; creating another one duplicates it.
    for {set win 1} {$win <= 20} {incr win} {
        catch {Movie window delete $win}
    }
    AutoRunPilotLocalization_Log "secondary Movie view windows removed"
}

proc AutoRunPilotLocalization_StartMovie {} {
    if {[catch {Movie start} err]} {
        AutoRunPilotLocalization_Log "Movie start failed: $err"
        return
    }

    AutoRunPilotLocalization_Log "Movie start issued"
    after 1500 AutoRunPilotLocalization_ResetMovieWindows
}

proc AutoRunPilotLocalization_StartSim {} {
    if {[catch {StartSim} err]} {
        AutoRunPilotLocalization_Log "StartSim failed: $err"
        return
    }
    AutoRunPilotLocalization_Log "StartSim issued; waiting for running"

    set wait_result [WaitForStatus running 330000]
    if {$wait_result == 0} {
        AutoRunPilotLocalization_Log "simulation running"
    } else {
        AutoRunPilotLocalization_Log \
            "simulation did not reach running within frozen startup budget"
    }
}

AutoRunPilotLocalization_Log "loading TestRun: $AutoRunPilotLocalization_TestRun"
if {[catch {LoadTestRun $AutoRunPilotLocalization_TestRun} err]} {
    AutoRunPilotLocalization_Log "LoadTestRun failed: $err"
} else {
    AutoRunPilotLocalization_Log "TestRun loaded"
    AutoRunPilotLocalization_StartMovie
    if {$AutoRunPilotLocalization_DeferStart} {
        AutoRunPilotLocalization_Log \
            "RC joint mode is ready; click the CarMaker Start button to begin"
    } else {
        after 3500 AutoRunPilotLocalization_StartSim
    }
}
