#pragma once

#include "BaseController.h"
#include <bitset>
#include <chrono>
#include <span>

// References used:
// https://github.com/libsdl-org/SDL/blob/main/src/joystick/hidapi/SDL_hidapi_switch2.c
// https://github.com/ndeadly/switch2_controller_research

namespace controllerlib
{
    struct Switch2ProCommand;

    class Switch2ProController : public BaseController
    {
    public:
        // The values go into every command header.
        enum class Transport : uint8_t
        {
            Usb = 0x00,
            Bluetooth = 0x01,
        };

        static constexpr uint16_t VendorId = 0x057e;
        static constexpr uint16_t ProductId = 0x2069;

        // The interfaces after these two are the headset jack's USB audio.
        static constexpr uint8_t HidInterfaceNumber = 0;
        static constexpr uint8_t CommandInterfaceNumber = 1;

        static constexpr uint8_t ReportInAddress = 0x81;
        static constexpr uint8_t ReportOutAddress = 0x01;
        static constexpr uint8_t CommandInAddress = 0x82;
        static constexpr uint8_t CommandOutAddress = 0x02;

        static constexpr uint8_t ReportIdCommon = 0x05;
        static constexpr uint8_t ReportIdPro = 0x09;
        static constexpr size_t ReportSize = 64;
        static constexpr size_t MaxReplySize = 0x50;

        Switch2ProController(std::unique_ptr<IUSBDevice> &&device, const ControllerConfig &config, std::unique_ptr<ILogger> &&logger, Transport transport = Transport::Usb);
        virtual ~Switch2ProController() override;

        // SYNC held: the pad accepts any host. Otherwise it advertises for the console it is paired with.
        static bool IsPairingAdvertisement(std::span<const uint8_t> advertisement);

        virtual Status Initialize() override;
        virtual Status OpenInterfaces() override;
        virtual void CloseInterfaces() override;

        bool Support(ControllerFeature feature) const override { return feature == SUPPORTS_RUMBLE || feature == SUPPORTS_MOTION; }

        virtual Status ParseData(uint8_t *buffer, size_t size, RawInputData *rawData, uint16_t *input_idx) override;
        virtual Status SetRumble(uint16_t input_idx, const RumbleValue &rumble) override;

        virtual size_t GetMaxInputBufferSize() override;

    protected:
        virtual Status ReadNextBuffer(uint8_t *buffer, size_t *size, uint16_t *input_idx, uint32_t timeout_us) override;

    private:
        static constexpr size_t FlashBlockSize = 0x40;

        struct AxisCalibration
        {
            int32_t min = 548;
            int32_t center = 2048;
            int32_t max = 3548;
        };

        struct StickCalibration
        {
            AxisCalibration x;
            AxisCalibration y;
        };

        Status OpenEndpoints(IUSBInterface &interface);
        Status SendCommands(std::span<const Switch2ProCommand> commands);
        Status SendCommand(const Switch2ProCommand &command, uint8_t (&reply)[MaxReplySize], size_t expectedSize);
        Status ReadReply(const Switch2ProCommand &command, uint8_t (&reply)[MaxReplySize], size_t expectedSize, size_t *receivedSize);
        Status ReadFlashBlock(const char *name, uint32_t address, uint8_t (&block)[FlashBlockSize]);
        Status ReadStickCalibration();
        Status ReadGyroBias();
        Status SendRumble();

        static bool ParseStickCalibration(const uint8_t *data, StickCalibration *stick);
        static void ParseStick(const uint8_t *data, const StickCalibration &stick, float *x, float *y);

        const Transport m_transport;

        // Kept out of m_inPipe and m_outPipe: the polling loop would sweep the command endpoint too.
        IUSBEndpoint *m_commandIn = nullptr;
        IUSBEndpoint *m_commandOut = nullptr;

        StickCalibration m_leftStick;
        StickCalibration m_rightStick;
        float m_gyroBias[3]{};

        RumbleValue m_rumble;
        std::chrono::steady_clock::time_point m_rumbleSentAt;
        uint8_t m_rumbleCounter = 0;

        std::bitset<256> m_seenReportIds;
    };
} // namespace controllerlib
