#pragma once
#include <switch.h>
#include "IUSBDevice.h"

// One plugged device as controller_handler keeps it: a gamepad (SwitchVirtualGamepadHandler)
// or a keyboard or mouse (SwitchKeyboardMouseHandler).
class SwitchDeviceHandler
{
    u32 m_nonUsbId = 0;

public:
    virtual ~SwitchDeviceHandler() = default;

    virtual Result Initialize() = 0;
    virtual controllerlib::IUSBDevice *GetDevice() = 0;

    // A device that did not come from USB has no usbHs interface to be found among the plugged
    // ones, so RemoveAllNonPlugged() must leave it alone. 0 for a USB device.
    inline void SetNonUsbId(u32 id) { m_nonUsbId = id; }
    inline u32 GetNonUsbId() const { return m_nonUsbId; }
};
