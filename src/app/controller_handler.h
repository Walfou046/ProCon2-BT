#pragma once

#include "IController.h"
#include "config_handler.h"
#include <switch.h>
namespace syscon::controllers
{
    bool IsAtControllerLimit();

    Result Insert(std::unique_ptr<controllerlib::IController> &&controllerPtr);
    Result InsertKeyboard(std::unique_ptr<controllerlib::IUSBDevice> &&device);
    Result InsertMouse(std::unique_ptr<controllerlib::IUSBDevice> &&device);
    void RemoveAllNonPlugged(const std::vector<s32> &interfaceIDsPlugged);

    // For a controller that did not come from USB, which RemoveAllNonPlugged() leaves alone. An id
    // is never used twice: removing a controller that Clear() already released does nothing.
    Result InsertNonUsb(std::unique_ptr<controllerlib::IController> &&controllerPtr, u32 *id);
    void RemoveNonUsb(u32 id);

    void SetPollingParameters(int32_t _polling_timeout_ms, s8 _thread_priority);

    // Chooses which virtual-pad handler Insert() creates (MITM vs hiddbg/HDLS).
    void SetMode(config::VirtualPadMode mode);

    void Initialize();
    void Clear();
} // namespace syscon::controllers