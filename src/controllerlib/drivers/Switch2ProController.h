#pragma once

#include "BaseController.h"
#include <bitset>

// References used:
// https://github.com/libsdl-org/SDL/blob/main/src/joystick/hidapi/SDL_hidapi_switch2.c
// https://github.com/ndeadly/switch2_controller_research

namespace controllerlib
{
    struct Switch2ProCommand;

    class Switch2ProController : public BaseController
    {
    public:
        static constexpr uint16_t VendorId = 0x057e;
        static constexpr uint16_t ProductId = 0x2069;

        // The interfaces after these two are the headset jack's USB audio.
        static constexpr uint8_t HidInterfaceNumber = 0;
        static constexpr uint8_t CommandInterfaceNumber = 1;

        Switch2ProController(std::unique_ptr<IUSBDevice> &&device, const ControllerConfig &config, std::unique_ptr<ILogger> &&logger);
        virtual ~Switch2ProController() override;

        virtual Status Initialize() override;
        virtual Status OpenInterfaces() override;
        virtual void CloseInterfaces() override;

        virtual Status ParseData(uint8_t *buffer, size_t size, RawInputData *rawData, uint16_t *input_idx) override;

        virtual size_t GetMaxInputBufferSize() override;

    private:
        static constexpr size_t FlashBlockSize = 0x40;
        static constexpr size_t FlashReplySize = 0x10 + FlashBlockSize;

        Status OpenEndpoints(IUSBInterface &interface);
        Status SendCommand(const Switch2ProCommand &command, uint8_t (&reply)[FlashReplySize], size_t expectedSize);
        Status ReadReply(const Switch2ProCommand &command, uint8_t (&reply)[FlashReplySize], size_t expectedSize, size_t *receivedSize);
        Status ReadFlashBlock(const char *name, uint32_t address, uint8_t (&block)[FlashBlockSize]);

        // Kept out of m_inPipe and m_outPipe: the polling loop would sweep the command endpoint too.
        IUSBEndpoint *m_commandIn = nullptr;
        IUSBEndpoint *m_commandOut = nullptr;

        std::bitset<256> m_seenReportIds;
    };
} // namespace controllerlib
