#pragma once

#include "config_handler.h"

/*
    The Switch 2 Pro Controller over Bluetooth LE (config.ini: switch2pro_bluetooth=1).

    The console never lists that pad, so sys-con scans for it, connects to it and hands it to
    controllers::Insert(). Nothing is written to the pad, so it does not remember the console:
    SYNC has to be held for every connection. One pad at a time.
*/
namespace syscon::bluetooth
{
    void Initialize(const config::GlobalConfig &globalConfig);
    void Exit();

    // Called from the PSC thread, before the controllers are released and once awake again.
    void OnSleep();
    void OnWake();
} // namespace syscon::bluetooth
