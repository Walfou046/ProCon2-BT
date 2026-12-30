#pragma once

#include "config_handler.h"

/*
    The Switch 2 Pro Controller and the Joy-Con 2 over Bluetooth LE (config.ini: switch2pro_bluetooth=1).

    The console never lists these pads, so sys-con scans for them, connects to them and hands them to
    controllers::Insert(). Nothing is written to a pad, so it does not remember the console: SYNC has
    to be held for every connection.

    Up to four pads, the most the console accepts. A controller is a Pro Controller, a Joy-Con 2 held
    sideways, or a (L) and a (R) as one pad, and it is replaced when the other Joy-Con 2 comes or goes.
*/
namespace syscon::bluetooth
{
    void Initialize(const config::GlobalConfig &globalConfig);
    void Exit();

    // Called from the PSC thread, before the controllers are released and once awake again.
    void OnSleep();
    void OnWake();
} // namespace syscon::bluetooth
