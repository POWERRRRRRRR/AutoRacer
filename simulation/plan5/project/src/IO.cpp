/*
 *****************************************************************************
 *  CarMaker - Version 15.1
 *  Virtual Test Driving Tool
 *
 *  Copyright ©1998-2026 IPG Automotive GmbH. All rights reserved.
 *  www.ipg-automotive.com
 *****************************************************************************
 *
 * Connection to I/O hardware of the CarMaker HIL test stand
 *
 * Connected test rig: ???
 *
 *****************************************************************************
 *
 * Functions
 * ---------
 *
 * - IO_Init_First ()
 * - IO_Init_Finalize ()
 * - IO_Init ()
 * - IO_Param_Get ()
 * - IO_BeginCycle ()
 * - IO_In ()
 * - IO_Out ()
 * - IO_Cleanup ()
 *
 *****************************************************************************
 */

#include <Global.h>

#include <string.h>

#include <CarMaker.h>

#if defined(XENO)
# include <mio.h>
#endif /* defined(XENO) */
#if defined(CM_HIL)
# include <FailSafeTester.h>
#endif /* defined(CM_HIL) */

#include "IOVec.h"

/*** I/O vector */
tIOVec IO;

/*** I/O configuration */

/* int IO_None; DON'T define - Variable is predefined by CarMaker! */

static struct tIOConfig IOConfiguration[] = {
    /* This table should contain one line for each IO_xyz-flag in IOVec.h */
    /*  { <Flagvar>,	<Name for -io>,	<Description for -help> },     */
    {    &IO_None,     "none",                                  "No I/O"}, /* Always keep this first line! */
    {        NULL,       NULL,                                      NULL}  /* End of table */
};

/*****************************************************************************/

/*
 * IO_Init_First ()
 *
 * First, low level initialization of the IO module
 *
 * Call:
 * - one times at start of program
 * - no realtime conditions
 */

int
IO_Init_First(void)
{
    memset(&IO, 0, sizeof(IO));

    IO_SetConfigurations(IOConfiguration);


    return 0;
}

/*
 * IO_Init ()
 *
 * initialization
 * - i/o hardware
 * - add variables to data dictionary
 *
 * call:
 * - single call at program start
 */

int
IO_Init(void)
{
    Log("I/O Configuration: %s\n", IO_ListNames(NULL, 1));

    /* hardware configuration "none" */
    if (IO_None) {
        return 0;
    }
# if defined(CM_HIL)
    int nErrors = Log_nError;

    /*** MIO initialization */
    if (MIO_Init(NULL) < 0) {
        LogErrF(EC_General, "MIO initialization failed. I/O disabled (1)");
        IO_SelectNone();
        return -1;
    }
    MIO_SetAppState(0.0, MIO_SimState_AppInit);
    // MIO_ModuleShow();

    /* check for MIO errors */
    if (nErrors != Log_nError) {
        LogErrF(EC_General, "MIO initialization failed. I/O disabled (2)");
        IO_SelectNone();
        return -1;
    }
# endif /* defined(CM_HIL) */

#if defined(XENO)
    /*** Fail Safe Tester */
    FST_ConfigureCAN();
#endif /* defined(XENO) */

    return 0;
}

/*
 * IO_Init_Finalize ()
 *
 * last (deferred) I/O initialization step
 *
 * call:
 * - single call at program start in CarMaker_FinishStartup()
 */

int
IO_Init_Finalize(void)
{
    return 0;
}

/*
 * IO_Param_Get ()
 *
 * Get i/o configuration parameters
 * - calibration
 * - constant values
 * - ids
 */

int
IO_Param_Get(tInfos *inf)
{
    unsigned nError = GetInfoErrorCount();
#if defined(CM_HIL)
    /* ignition off */
    SetKl15(0);
#endif /* defined(CM_HIL) */

    if (IO_None) {
        return 0;
    }

    return nError != GetInfoErrorCount() ? -1 : 0;
}

void
IO_BeginCycle(void)
{
# if defined(CM_HIL)
    MIO_SetAppState(TimeGlobal, (tMIO_SimState) SimCore_State2MIO_SimState(SimCore.State));
# endif /* defined(CM_HIL) */
}

/*
 * IO_In ()
 *
 * reading signals from hardware / ECU
 *
 * CycleNo: simulation cycle counter, incremented every loop/millisecond
 *
 * call:
 * - in the main loop
 * - first function call in main loop, after waiting for next loop
 * - just before User_In()
 * - pay attention to realtime condition
 */

void
IO_In(unsigned CycleNo)
{
#if defined(CM_HIL)
    CAN_Msg Msg;

    IO.DeltaT = SimCore.DeltaT;
    IO.T      = TimeGlobal;
    if (IO_None) {
        return;
    }

    /*** Fail Safe Tester messages */
    if (FST_IsActive()) {
# if defined(XENO)
        while (MIO_M51_Recv(FST_CAN_Slot, FST_CAN_Ch, &Msg) == 0) {
            FST_MsgIn(CycleNo, &Msg);
        }
# endif /* defined(XENO) */
    }
#endif  /* defined(CM_HIL) */

}

/*
 * IO_Out ()
 *
 * writing signals to hardware / ECU
 *
 * CycleNo: simulation cycle counter, incremented every loop/millisecond
 *
 * call:
 * - in the main loop
 * - last function call in main loop
 * - just after User_Out()
 * - pay attention to realtime condition
 */

void
IO_Out(unsigned CycleNo)
{
    if (IO_None) {
        return;
    }
#if defined(CM_HIL)
    /*** Messages to the Fail Safe Tester */
    FST_MsgOut(CycleNo);
#endif  /* defined(CM_HIL) */

}

/*
 * IO_Cleanup ()
 *
 * Uninits all MIO hardware:
 * - puts M-Modules into reset state
 * - frees unneeded memory
 */

void
IO_Cleanup(void)
{
    if (IO_None) {
        goto EndReturn;
    }

# if defined(CM_HIL)
    MIO_SetAppState(TimeGlobal, MIO_SimState_AppExit);
    MIO_ResetModules();
    MIO_DeleteAll();
# endif /* defined(CM_HIL) */

EndReturn:
    return;
}
