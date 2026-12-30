#pragma once

#include "BaseController.h"
#include <bitset>
#include <chrono>
#include <span>
#include <vector>

// References used:
// https://github.com/libsdl-org/SDL/blob/main/src/joystick/hidapi/SDL_hidapi_switch2.c
// https://github.com/ndeadly/switch2_controller_research

namespace controllerlib
{
    struct Switch2ProCommand;

    /*
        The Joy-Con 2 speak the Pro Controller's protocol. This controller is made of one or two pads:
        a Pro Controller, a Joy-Con 2 held sideways, or a (L) and a (R) played as one pad.
    */
    class Switch2ProController : public BaseController
    {
    public:
        // The values are the product ids.
        enum class Model : uint16_t
        {
            JoyConRight = 0x2066,
            JoyConLeft = 0x2067,
            Pro = 0x2069,
        };

        // The values go into every command header.
        enum class Transport : uint8_t
        {
            Usb = 0x00,
            Bluetooth = 0x01,
        };

        static constexpr uint16_t VendorId = 0x057e;
        static constexpr uint16_t ProductId = static_cast<uint16_t>(Model::Pro);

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

        // The device has one HID and one command interface for each model, in the same order.
        Switch2ProController(std::unique_ptr<IUSBDevice> &&device, const ControllerConfig &config, std::unique_ptr<ILogger> &&logger, Transport transport = Transport::Usb, const std::vector<Model> &models = {Model::Pro});
        virtual ~Switch2ProController() override;

        // SYNC held: the pad accepts any host. Otherwise it advertises for the console it is paired with.
        static bool IsPairingAdvertisement(std::span<const uint8_t> advertisement, Model model);

        // For a common report, whatever the model.
        static bool IsCPressed(std::span<const uint8_t> report);

        virtual Status Initialize() override;
        virtual Status OpenInterfaces() override;
        virtual void CloseInterfaces() override;

        bool Support(ControllerFeature feature) const override { return feature == SUPPORTS_RUMBLE || feature == SUPPORTS_MOTION; }

        virtual Status ParseData(uint8_t *buffer, size_t size, RawInputData *rawData, uint16_t *input_idx) override;
        virtual Status SetRumble(uint16_t input_idx, const RumbleValue &rumble) override;
        virtual void SetPlayer(uint16_t input_idx, int player) override;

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

        struct Pad
        {
            Model model = Model::Pro;

            IUSBEndpoint *reportIn = nullptr;
            IUSBEndpoint *reportOut = nullptr;
            IUSBEndpoint *commandIn = nullptr;
            IUSBEndpoint *commandOut = nullptr;

            // The left and the right stick of a Pro Controller. A Joy-Con 2 only has the first, on both sides.
            StickCalibration sticks[2];
            float gyroBias[3]{};

            std::bitset<256> seenReportIds;
        };

        bool IsPair() const { return m_pads.size() == 2; }

        Status OpenEndpoints(IUSBInterface &interface, Pad &pad);
        Status Start(Pad &pad);
        Status SendCommands(Pad &pad, std::span<const Switch2ProCommand> commands);
        Status SendCommand(Pad &pad, const Switch2ProCommand &command, uint8_t (&reply)[MaxReplySize], size_t expectedSize);
        Status ReadReply(Pad &pad, const Switch2ProCommand &command, uint8_t (&reply)[MaxReplySize], size_t expectedSize, size_t *receivedSize);
        Status ReadFlashBlock(Pad &pad, const char *name, uint32_t address, uint8_t (&block)[FlashBlockSize]);
        Status ReadStickCalibration(Pad &pad);
        Status ReadGyroBias(Pad &pad);
        Status SendRumble();
        Status SendRumble(Pad &pad);

        static bool ParseStickCalibration(const uint8_t *data, StickCalibration *stick);
        static void ParseStick(const uint8_t *data, const StickCalibration &stick, float *x, float *y);

        const Transport m_transport;

        // m_inPipe and m_outPipe hold the report endpoints in the same order, so an endpoint index is a pad index.
        std::vector<Pad> m_pads;

        // Each half of a pair only reports its own buttons and stick.
        RawInputData m_state;

        RumbleValue m_rumble;
        std::chrono::steady_clock::time_point m_rumbleSentAt;
        uint8_t m_rumbleCounter = 0;
    };
} // namespace controllerlib
