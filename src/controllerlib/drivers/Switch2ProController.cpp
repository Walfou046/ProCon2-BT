#include "drivers/Switch2ProController.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace controllerlib
{
    struct Switch2ProCommand
    {
        const char *name;
        uint8_t id;
        uint8_t subcommand;
        uint8_t dataSize;
        uint8_t data[20];
    };

    namespace
    {
        constexpr size_t CommandHeaderSize = 8;
        constexpr uint8_t DirectionRequest = 0x91;
        constexpr uint8_t DirectionReply = 0x01;
        constexpr uint64_t UsbReplyTimeoutUs = 100 * 1000;
        constexpr uint64_t BluetoothReplyTimeoutUs = 1000 * 1000;
        constexpr int MaxPacketsPerReply = 4;

        constexpr size_t FlashAddressOffset = 0x0C;
        constexpr size_t FlashDataOffset = 0x10;

        // Buttons, sticks, motion and rumble.
        constexpr uint8_t Features = 0x27;

        constexpr Switch2ProCommand FirstCommand{"07/01 (unknown)", 0x07, 0x01, 0, {}};
        // SDL's patterns.
        constexpr uint8_t PlayerLights[] = {0x01, 0x03, 0x07, 0x0F, 0x09, 0x05, 0x0D, 0x06};
        constexpr Switch2ProCommand MakePlayerLed(int player)
        {
            return {"09/07 (player LED)", 0x09, 0x07, 8, {PlayerLights[(player - 1) % std::size(PlayerLights)]}};
        }
        constexpr Switch2ProCommand FeatureMask{"0C/02 (feature mask)", 0x0C, 0x02, 4, {Features}};
        constexpr Switch2ProCommand EnableFeatures{"0C/04 (enable features)", 0x0C, 0x04, 4, {Features}};
        constexpr Switch2ProCommand RumbleSetup{"0A/08 (rumble data)", 0x0A, 0x08, 20, {0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x35, 0x00, 0x46}};

        /*
            Order and bytes from SDL_hidapi_switch2.c (SDL, zlib license, Copyright (C) Sam
            Lantinga), which names several of them "unknown purpose". The pad stays silent until
            03/0D. SDL picks report 0x09; 0x05 carries the motion samples uncompressed.

            Never add 02/02, 02/03, 02/05, 03/07-09, 06/02, 06/03, 15/xx or any 0D/xx here: they
            write the pad's flash, its pairing or its firmware.
        */
        constexpr Switch2ProCommand UsbStart[] = {
            FirstCommand,
            FeatureMask,
            {"11/01 (unknown)", 0x11, 0x01, 0, {}},
            RumbleSetup,
            EnableFeatures,
            {"01/0C (unknown)", 0x01, 0x0C, 0, {}},
            {"01/01 (enable rumble)", 0x01, 0x01, 0, {}},
            {"03/0A (select report)", 0x03, 0x0A, 4, {Switch2ProController::ReportIdCommon}},
            {"03/0D (start reports)", 0x03, 0x0D, 8, {0x01, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}},
            MakePlayerLed(1),
        };

        // The lights are set again once the console has given the pad its player number.
        constexpr Switch2ProCommand BluetoothGreeting[] = {FirstCommand, MakePlayerLed(1), FeatureMask};
        // Over Bluetooth, subscribing to a report selects and starts it.
        constexpr Switch2ProCommand BluetoothStart[] = {RumbleSetup, EnableFeatures};

        constexpr size_t StickCalibrationSize = 9;
        constexpr uint8_t UserCalibrationMagic[] = {0xB2, 0xA1};

        constexpr uint32_t GyroCalibrationAddress = 0x13040;
        constexpr size_t GyroBiasOffset = 4;
        constexpr float MaxGyroBias = 0.5f;

        // The numbers are the pins documented in config.ini.
        struct ButtonBit
        {
            uint8_t offset;
            uint8_t mask;
            PinId pin;
        };

        constexpr PinId PinB{1}, PinA{2}, PinY{3}, PinX{4}, PinR{5}, PinZR{6}, PinPlus{7}, PinRightStick{8};
        constexpr PinId PinL{9}, PinZL{10}, PinMinus{11}, PinLeftStick{12}, PinHome{13}, PinCapture{14}, PinGR{15}, PinGL{16}, PinC{17};
        constexpr PinId PinLeftSL{18}, PinLeftSR{19}, PinRightSL{20}, PinRightSR{21};

        constexpr ButtonBit CommonButtons[] = {
            {5, 0x01, PinY}, {5, 0x02, PinX}, {5, 0x04, PinB}, {5, 0x08, PinA}, {5, 0x40, PinR}, {5, 0x80, PinZR},
            {6, 0x01, PinMinus}, {6, 0x02, PinPlus}, {6, 0x04, PinRightStick}, {6, 0x08, PinLeftStick}, {6, 0x10, PinHome}, {6, 0x20, PinCapture}, {6, 0x40, PinC},
            {7, 0x01, DPAD_DOWN_BUTTON_ID}, {7, 0x02, DPAD_UP_BUTTON_ID}, {7, 0x04, DPAD_RIGHT_BUTTON_ID}, {7, 0x08, DPAD_LEFT_BUTTON_ID}, {7, 0x40, PinL}, {7, 0x80, PinZL},
            {8, 0x01, PinGR}, {8, 0x02, PinGL},
        };

        constexpr ButtonBit ProButtons[] = {
            {3, 0x01, PinB}, {3, 0x02, PinA}, {3, 0x04, PinY}, {3, 0x08, PinX}, {3, 0x10, PinR}, {3, 0x20, PinZR}, {3, 0x40, PinPlus}, {3, 0x80, PinRightStick},
            {4, 0x01, DPAD_DOWN_BUTTON_ID}, {4, 0x02, DPAD_RIGHT_BUTTON_ID}, {4, 0x04, DPAD_LEFT_BUTTON_ID}, {4, 0x08, DPAD_UP_BUTTON_ID}, {4, 0x10, PinL}, {4, 0x20, PinZL}, {4, 0x40, PinMinus}, {4, 0x80, PinLeftStick},
            {5, 0x01, PinHome}, {5, 0x02, PinCapture}, {5, 0x04, PinGR}, {5, 0x08, PinGL}, {5, 0x10, PinC},
        };

        constexpr ButtonBit JoyConLeftButtons[] = {
            {6, 0x01, PinMinus}, {6, 0x08, PinLeftStick}, {6, 0x20, PinCapture},
            {7, 0x01, DPAD_DOWN_BUTTON_ID}, {7, 0x02, DPAD_UP_BUTTON_ID}, {7, 0x04, DPAD_RIGHT_BUTTON_ID}, {7, 0x08, DPAD_LEFT_BUTTON_ID},
            {7, 0x10, PinLeftSR}, {7, 0x20, PinLeftSL}, {7, 0x40, PinL}, {7, 0x80, PinZL},
        };

        constexpr ButtonBit JoyConRightButtons[] = {
            {5, 0x01, PinY}, {5, 0x02, PinX}, {5, 0x04, PinB}, {5, 0x08, PinA},
            {5, 0x10, PinRightSR}, {5, 0x20, PinRightSL}, {5, 0x40, PinR}, {5, 0x80, PinZR},
            {6, 0x02, PinPlus}, {6, 0x04, PinRightStick}, {6, 0x10, PinHome}, {6, 0x40, PinC},
        };

        /*
            Held sideways, SL and SR up: the four buttons go by their place once turned, SL and SR are
            the shoulder buttons, and L or R stands for the trigger that side does not have.
        */
        constexpr ButtonBit SidewaysLeftButtons[] = {
            {6, 0x01, PinPlus}, {6, 0x08, PinLeftStick}, {6, 0x20, PinCapture},
            {7, 0x01, PinA}, {7, 0x02, PinY}, {7, 0x04, PinX}, {7, 0x08, PinB},
            {7, 0x10, PinR}, {7, 0x20, PinL}, {7, 0x40, PinZR}, {7, 0x80, PinZL},
        };

        constexpr ButtonBit SidewaysRightButtons[] = {
            {5, 0x01, PinX}, {5, 0x02, PinA}, {5, 0x04, PinY}, {5, 0x08, PinB},
            {5, 0x10, PinR}, {5, 0x20, PinL}, {5, 0x40, PinZL}, {5, 0x80, PinZR},
            {6, 0x02, PinPlus}, {6, 0x04, PinLeftStick}, {6, 0x10, PinHome}, {6, 0x40, PinC},
        };

        struct StickField
        {
            size_t offset;
            size_t calibration;
            AnalogAxis x;
            AnalogAxis y;
        };

        constexpr StickField CommonSticks[] = {{11, 0, AnalogAxis::X, AnalogAxis::Y}, {14, 1, AnalogAxis::Z, AnalogAxis::Rz}};
        constexpr StickField ProSticks[] = {{6, 0, AnalogAxis::X, AnalogAxis::Y}, {9, 1, AnalogAxis::Z, AnalogAxis::Rz}};
        constexpr StickField JoyConLeftSticks[] = {{11, 0, AnalogAxis::X, AnalogAxis::Y}};
        constexpr StickField JoyConRightSticks[] = {{14, 0, AnalogAxis::Z, AnalogAxis::Rz}};
        constexpr StickField SidewaysRightSticks[] = {{14, 0, AnalogAxis::X, AnalogAxis::Y}};

        // How the pad is turned, seen from above.
        enum class Turn
        {
            None,
            Left,
            Right,
        };

        struct ReportLayout
        {
            std::span<const ButtonBit> buttons;
            std::span<const StickField> sticks;
            bool motion;
            Turn turn;
        };

        // Report 0x09 packs its motion samples in an undocumented format.
        constexpr ReportLayout CommonLayout{CommonButtons, CommonSticks, true, Turn::None};
        constexpr ReportLayout ProLayout{ProButtons, ProSticks, false, Turn::None};

        // A pair is aimed with its right hand.
        constexpr ReportLayout JoyConLeftLayout{JoyConLeftButtons, JoyConLeftSticks, false, Turn::None};
        constexpr ReportLayout JoyConRightLayout{JoyConRightButtons, JoyConRightSticks, true, Turn::None};
        constexpr ReportLayout SidewaysLeftLayout{SidewaysLeftButtons, JoyConLeftSticks, true, Turn::Left};
        constexpr ReportLayout SidewaysRightLayout{SidewaysRightButtons, SidewaysRightSticks, true, Turn::Right};

        const ReportLayout *FindLayout(Switch2ProController::Model model, bool paired, uint8_t reportId)
        {
            const bool common = reportId == Switch2ProController::ReportIdCommon;
            switch (model)
            {
                case Switch2ProController::Model::JoyConLeft:
                    return !common ? nullptr : paired ? &JoyConLeftLayout : &SidewaysLeftLayout;
                case Switch2ProController::Model::JoyConRight:
                    return !common ? nullptr : paired ? &JoyConRightLayout : &SidewaysRightLayout;
                case Switch2ProController::Model::Pro:
                    // The pad can keep sending 0x09 for a while after accepting 0x05.
                    return common ? &CommonLayout : reportId == Switch2ProController::ReportIdPro ? &ProLayout : nullptr;
            }
            return nullptr;
        }

        // Both sticks and motion measure to the right, then toward the player.
        void Rotate(Turn turn, float &right, float &near)
        {
            if (turn == Turn::None)
                return;

            const float sign = turn == Turn::Left ? 1.0f : -1.0f;
            const float previousRight = right;
            right = sign * near;
            near = -sign * previousRight;
        }

        constexpr size_t AccelOffset = 0x31;
        constexpr size_t GyroOffset = 0x37;
        constexpr float AccelScale = 8.0f * StandardGravity / 32767.0f;
        constexpr float GyroScale = 34.8f / 32767.0f;

        // SDL's cap: full scale can damage the actuators.
        constexpr uint32_t MaxRumbleAmplitude = 453;
        constexpr std::chrono::milliseconds RumbleRefresh{12};
        constexpr uint8_t RumbleReportId = 0x02;
        constexpr size_t RumbleLeftOffset = 0x01;
        constexpr size_t RumbleRightOffset = 0x11;
        constexpr size_t RumbleFrameSize = 5;
        constexpr size_t BluetoothRumbleSize = 0x21;
        constexpr size_t JoyConRumbleSize = 0x11;
        constexpr int BluetoothRumbleFrames = 3; // 5 ms each

        int16_t ReadInt16(const uint8_t *data)
        {
            return static_cast<int16_t>(data[0] | (data[1] << 8));
        }

        // The console idles at 0x112 and 0x187, taken as hid's own 160 Hz and 320 Hz.
        uint64_t RumbleFrequencyCode(float frequency)
        {
            const float code = 0x112 + (0x187 - 0x112) * std::log2(std::max(frequency, 1.0f) / 160.0f);
            return static_cast<uint64_t>(std::lround(std::clamp(code, 0.0f, 1023.0f)));
        }

        void EncodeRumble(uint8_t *data, uint8_t counter, const RumbleActuator &actuator, int frames)
        {
            const uint64_t frame = RumbleFrequencyCode(actuator.freq_high) |
                                   static_cast<uint64_t>(BaseController::ScaleAmplitude(actuator.amp_high, MaxRumbleAmplitude)) << 10 |
                                   RumbleFrequencyCode(actuator.freq_low) << 20 |
                                   static_cast<uint64_t>(BaseController::ScaleAmplitude(actuator.amp_low, MaxRumbleAmplitude)) << 30;

            *data++ = 0x50 | (counter & 0x0F);
            for (size_t i = 0; i < frames * RumbleFrameSize; i++)
                data[i] = static_cast<uint8_t>(frame >> (8 * (i % RumbleFrameSize)));
        }

        const RumbleActuator &Strongest(const RumbleValue &rumble)
        {
            const auto peak = [](const RumbleActuator &actuator) { return std::max(actuator.amp_low, actuator.amp_high); };
            return peak(rumble.right) > peak(rumble.left) ? rumble.right : rumble.left;
        }
    } // namespace

    Switch2ProController::Switch2ProController(std::unique_ptr<IUSBDevice> &&device, const ControllerConfig &config, std::unique_ptr<ILogger> &&logger, Transport transport, const std::vector<Model> &models)
        : BaseController(std::move(device), config, std::move(logger)),
          m_transport(transport)
    {
        for (Model model : models)
            m_pads.emplace_back().model = model;
    }

    Switch2ProController::~Switch2ProController()
    {
    }

    bool Switch2ProController::IsPairingAdvertisement(std::span<const uint8_t> advertisement, Model model)
    {
        // Manufacturer data: Nintendo (0x0553), then the vendor and product ids.
        const uint16_t product = static_cast<uint16_t>(model);
        const uint8_t signature[] = {0xFF, 0x53, 0x05, 0x01, 0x00, 0x03, 0x7E, 0x05, static_cast<uint8_t>(product), static_cast<uint8_t>(product >> 8)};
        constexpr ptrdiff_t HostAddressOffset = 13;
        constexpr ptrdiff_t HostAddressSize = 6;

        const auto found = std::search(advertisement.begin(), advertisement.end(), std::begin(signature), std::end(signature));
        if (advertisement.end() - found < HostAddressOffset + HostAddressSize)
            return false;

        const auto host = found + HostAddressOffset;
        return std::all_of(host, host + HostAddressSize, [](uint8_t byte) { return byte == 0; });
    }

    bool Switch2ProController::IsCPressed(std::span<const uint8_t> report)
    {
        const auto bit = std::ranges::find(CommonButtons, PinC, &ButtonBit::pin);
        return report.size() > bit->offset && (report[bit->offset] & bit->mask) != 0;
    }

    Status Switch2ProController::OpenInterfaces()
    {
        Status result = m_device->Open();
        if (result != Status::Success)
            return result;

        size_t hidInterfaces = 0;
        size_t commandInterfaces = 0;
        for (auto &&interface : m_device->GetInterfaces())
        {
            const uint8_t number = interface->GetDescriptor()->bInterfaceNumber;
            if (number != HidInterfaceNumber && number != CommandInterfaceNumber)
            {
                m_logger->Log(LogLevel::Info, "Switch2Pro: Interface %d left closed", number);
                continue;
            }

            size_t &opened = number == HidInterfaceNumber ? hidInterfaces : commandInterfaces;
            if (opened == m_pads.size())
            {
                m_logger->Log(LogLevel::Error, "Switch2Pro: Interface %d found more than %d times", number, static_cast<int>(m_pads.size()));
                return Status::InvalidEndpoint;
            }
            Pad &pad = m_pads[opened++];

            if ((result = interface->Open()) != Status::Success)
            {
                m_logger->Log(LogLevel::Error, "Switch2Pro: Failed to open interface %d (%s)", number, ToString(result));
                return result;
            }

            m_interfaces.push_back(interface.get());

            if ((result = OpenEndpoints(*interface, pad)) != Status::Success)
                return result;
        }

        for (const Pad &pad : m_pads)
        {
            if (pad.reportIn == nullptr || pad.reportOut == nullptr || pad.commandIn == nullptr || pad.commandOut == nullptr)
            {
                m_logger->Log(LogLevel::Error, "Switch2Pro: Endpoints 0x%02X/0x%02X/0x%02X/0x%02X not all present", ReportInAddress, ReportOutAddress, CommandInAddress, CommandOutAddress);
                return Status::InvalidEndpoint;
            }
            m_inPipe.push_back(pad.reportIn);
            m_outPipe.push_back(pad.reportOut);
        }

        return Status::Success;
    }

    Status Switch2ProController::OpenEndpoints(IUSBInterface &interface, Pad &pad)
    {
        for (uint8_t idx = 0; idx < 15; idx++)
        {
            for (IUSBEndpoint::Direction direction : {IUSBEndpoint::USB_ENDPOINT_IN, IUSBEndpoint::USB_ENDPOINT_OUT})
            {
                IUSBEndpoint *endpoint = interface.GetEndpoint(direction, idx);
                if (endpoint == nullptr)
                    continue;

                const IUSBEndpoint::EndpointDescriptor *descriptor = endpoint->GetDescriptor();
                const uint8_t address = descriptor->bEndpointAddress;
                if (address != ReportInAddress && address != ReportOutAddress && address != CommandInAddress && address != CommandOutAddress)
                    continue;

                const Status result = endpoint->Open(0);
                if (result != Status::Success)
                {
                    m_logger->Log(LogLevel::Error, "Switch2Pro: Failed to open endpoint 0x%02X (%s)", address, ToString(result));
                    return result;
                }

                m_logger->Log(LogLevel::Info, "Switch2Pro: Endpoint 0x%02X opened (Packet: %d bytes, interval: %d)", address, descriptor->wMaxPacketSize, descriptor->bInterval);

                if (address == ReportInAddress)
                    pad.reportIn = endpoint;
                else if (address == ReportOutAddress)
                    pad.reportOut = endpoint;
                else if (address == CommandInAddress)
                    pad.commandIn = endpoint;
                else
                    pad.commandOut = endpoint;
            }
        }

        return Status::Success;
    }

    void Switch2ProController::CloseInterfaces()
    {
        BaseController::CloseInterfaces();
        for (Pad &pad : m_pads)
            pad.reportIn = pad.reportOut = pad.commandIn = pad.commandOut = nullptr;
    }

    Status Switch2ProController::Initialize()
    {
        Status result = BaseController::Initialize();
        if (result != Status::Success)
            return result;

        for (Pad &pad : m_pads)
        {
            if ((result = Start(pad)) != Status::Success)
                return result;
        }
        return Status::Success;
    }

    /*
        A command left unanswered is logged and the sequence goes on, as in SDL: only the reports
        that follow tell whether the pad started. A write that fails means the pad is gone.
    */
    Status Switch2ProController::Start(Pad &pad)
    {
        const bool bluetooth = m_transport == Transport::Bluetooth;
        Status result = Status::Success;

        if (bluetooth && (result = SendCommands(pad, BluetoothGreeting)) != Status::Success)
            return result;
        if ((result = ReadStickCalibration(pad)) != Status::Success)
            return result;
        if ((result = ReadGyroBias(pad)) != Status::Success)
            return result;
        if ((result = SendCommands(pad, bluetooth ? std::span<const Switch2ProCommand>(BluetoothStart) : UsbStart)) != Status::Success)
            return result;

        m_logger->Log(LogLevel::Info, "Switch2Pro: Start sequence sent to the pad %04x, waiting for reports", static_cast<unsigned>(pad.model));
        return Status::Success;
    }

    // Waits for the answer of each pad, about 50 ms over Bluetooth.
    void Switch2ProController::SetPlayer(uint16_t input_idx, int player)
    {
        (void)input_idx;
        const Switch2ProCommand command[] = {MakePlayerLed(player)};
        for (Pad &pad : m_pads)
            (void)SendCommands(pad, command);
    }

    Status Switch2ProController::SendCommands(Pad &pad, std::span<const Switch2ProCommand> commands)
    {
        for (const Switch2ProCommand &command : commands)
        {
            uint8_t reply[MaxReplySize];
            if (SendCommand(pad, command, reply, CommandHeaderSize) == Status::WriteFailed)
                return Status::WriteFailed;
        }

        return Status::Success;
    }

    Status Switch2ProController::ReadStickCalibration(Pad &pad)
    {
        struct Source
        {
            const char *name;
            uint32_t address;
            size_t offset;
            size_t stick;
            bool user;
        };
        constexpr Source ProSources[] = {
            {"left stick factory calibration", 0x13080, 0x28, 0, false},
            {"right stick factory calibration", 0x130C0, 0x28, 1, false},
            {"left stick user calibration", 0x1FC040, sizeof(UserCalibrationMagic), 0, true},
            {"right stick user calibration", 0x1FC080, sizeof(UserCalibrationMagic), 1, true},
        };
        constexpr Source JoyConSources[] = {
            {"stick factory calibration", 0x13080, 0x28, 0, false},
            {"stick user calibration", 0x1FC040, sizeof(UserCalibrationMagic), 0, true},
        };

        for (const Source &source : pad.model == Model::Pro ? std::span<const Source>(ProSources) : JoyConSources)
        {
            uint8_t block[FlashBlockSize];
            const Status result = ReadFlashBlock(pad, source.name, source.address, block);
            if (result == Status::WriteFailed)
                return result;

            // Most pads were never calibrated by their user.
            if (result == Status::Success && source.user && std::memcmp(block, UserCalibrationMagic, sizeof(UserCalibrationMagic)) != 0)
                continue;

            if (result != Status::Success || !ParseStickCalibration(block + source.offset, &pad.sticks[source.stick]))
            {
                m_logger->Log(LogLevel::Warning, "Switch2Pro: %s missing or invalid", source.name);
                continue;
            }

            m_logger->Log(LogLevel::Info, "Switch2Pro: %s:", source.name);
            m_logger->LogBuffer(LogLevel::Info, block + source.offset, StickCalibrationSize);
        }

        return Status::Success;
    }

    // Three 12-bit pairs: center, then how far the stick goes above and below it.
    bool Switch2ProController::ParseStickCalibration(const uint8_t *data, StickCalibration *stick)
    {
        if (std::all_of(data, data + StickCalibrationSize, [](uint8_t byte) { return byte == 0xFF; }))
            return false;

        uint8_t bytes[StickCalibrationSize];
        std::memcpy(bytes, data, sizeof(bytes));

        const auto axis = [&bytes](uint32_t firstBit) -> AxisCalibration
        {
            const int32_t center = ReadBitsLE(bytes, firstBit, 12);
            const int32_t above = ReadBitsLE(bytes, firstBit + 24, 12);
            const int32_t below = ReadBitsLE(bytes, firstBit + 48, 12);
            return {center - below, center, center + above};
        };

        const StickCalibration parsed{axis(0), axis(12)};
        for (const AxisCalibration &calibration : {parsed.x, parsed.y})
        {
            if (calibration.min == calibration.center || calibration.max == calibration.center)
                return false;
        }

        *stick = parsed;
        return true;
    }

    // Offsets and unit (rad/s) from SDL_hidapi_switch2.c.
    Status Switch2ProController::ReadGyroBias(Pad &pad)
    {
        uint8_t block[FlashBlockSize];
        const Status result = ReadFlashBlock(pad, "gyro calibration", GyroCalibrationAddress, block);
        if (result == Status::WriteFailed)
            return result;
        if (result != Status::Success)
            return Status::Success;

        float bias[3];
        std::memcpy(bias, block + GyroBiasOffset, sizeof(bias));
        m_logger->Log(LogLevel::Info, "Switch2Pro: gyro bias:");
        m_logger->LogBuffer(LogLevel::Info, block + GyroBiasOffset, sizeof(bias));

        // Written so that NaN, which is what blank flash reads as, fails too.
        if (!std::all_of(std::begin(bias), std::end(bias), [](float value) { return std::abs(value) <= MaxGyroBias; }))
        {
            m_logger->Log(LogLevel::Warning, "Switch2Pro: Gyro bias out of range, ignored");
            return Status::Success;
        }

        std::memcpy(pad.gyroBias, bias, sizeof(pad.gyroBias));
        return Status::Success;
    }

    Status Switch2ProController::ReadFlashBlock(Pad &pad, const char *name, uint32_t address, uint8_t (&block)[FlashBlockSize])
    {
        const uint8_t addressBytes[4] = {static_cast<uint8_t>(address), static_cast<uint8_t>(address >> 8), static_cast<uint8_t>(address >> 16), static_cast<uint8_t>(address >> 24)};
        const Switch2ProCommand command = m_transport == Transport::Bluetooth
                                              ? Switch2ProCommand{name, 0x02, 0x04, 8, {FlashBlockSize, 0x7E, 0x00, 0x00, addressBytes[0], addressBytes[1], addressBytes[2], addressBytes[3]}}
                                              : Switch2ProCommand{name, 0x02, 0x01, 8, {0x00, 0x00, 0x00, 0x00, addressBytes[0], addressBytes[1], addressBytes[2], addressBytes[3]}};

        uint8_t reply[MaxReplySize];
        const Status result = SendCommand(pad, command, reply, sizeof(reply));
        if (result != Status::Success)
            return result;

        if (std::memcmp(reply + FlashAddressOffset, addressBytes, sizeof(addressBytes)) != 0)
        {
            m_logger->Log(LogLevel::Error, "Switch2Pro: %s: the reply is for another address", name);
            return Status::UnexpectedData;
        }

        std::memcpy(block, reply + FlashDataOffset, sizeof(block));
        return Status::Success;
    }

    Status Switch2ProController::SendCommand(Pad &pad, const Switch2ProCommand &command, uint8_t (&reply)[MaxReplySize], size_t expectedSize)
    {
        uint8_t packet[CommandHeaderSize + sizeof(command.data)]{command.id, DirectionRequest, static_cast<uint8_t>(m_transport), command.subcommand, 0x00, command.dataSize};
        std::memcpy(packet + CommandHeaderSize, command.data, command.dataSize);

        Status result = pad.commandOut->Write(packet, CommandHeaderSize + command.dataSize);
        if (result != Status::Success)
        {
            m_logger->Log(LogLevel::Error, "Switch2Pro: %s: not sent (%s)", command.name, ToString(result));
            return Status::WriteFailed;
        }

        size_t receivedSize = 0;
        result = ReadReply(pad, command, reply, expectedSize, &receivedSize);
        if (result != Status::Success)
        {
            m_logger->Log(LogLevel::Error, "Switch2Pro: %s: no valid reply (%s)", command.name, ToString(result));
            return result;
        }

        m_logger->Log(LogLevel::Info, "Switch2Pro: %s: answered (%d bytes)", command.name, static_cast<int>(receivedSize));
        m_logger->LogBuffer(LogLevel::Info, reply, std::min(receivedSize, FlashDataOffset));
        return Status::Success;
    }

    // Each read returns one packet; over USB a flash block needs two.
    Status Switch2ProController::ReadReply(Pad &pad, const Switch2ProCommand &command, uint8_t (&reply)[MaxReplySize], size_t expectedSize, size_t *receivedSize)
    {
        const uint64_t timeout_us = m_transport == Transport::Bluetooth ? BluetoothReplyTimeoutUs : UsbReplyTimeoutUs;
        size_t received = 0;

        for (int packet = 0; packet < MaxPacketsPerReply; packet++)
        {
            size_t size = sizeof(reply) - received;
            const Status result = pad.commandIn->Read(reply + received, &size, timeout_us);
            if (result != Status::Success)
                return result;

            if (received == 0 && (size < CommandHeaderSize || reply[0] != command.id || reply[1] != DirectionReply || reply[3] != command.subcommand))
            {
                m_logger->Log(LogLevel::Warning, "Switch2Pro: %s: skipped a packet that is not its reply", command.name);
                m_logger->LogBuffer(LogLevel::Warning, reply, std::min(size, FlashDataOffset));
                continue;
            }

            received += size;
            if (received >= expectedSize)
            {
                *receivedSize = received;
                return Status::Success;
            }
        }

        return Status::UnexpectedData;
    }

    // input_idx comes in as the pad the report was read from.
    Status Switch2ProController::ParseData(uint8_t *buffer, size_t size, RawInputData *rawData, uint16_t *input_idx)
    {
        Pad &pad = m_pads[*input_idx];
        *input_idx = 0;

        if (size < 1)
            return Status::UnexpectedData;

        const uint8_t reportId = buffer[0];
        if (!pad.seenReportIds.test(reportId))
        {
            pad.seenReportIds.set(reportId);
            m_logger->Log(LogLevel::Info, "Switch2Pro: First report 0x%02X (%d bytes) from the pad %04x", reportId, static_cast<int>(size), static_cast<unsigned>(pad.model));
            m_logger->LogBuffer(LogLevel::Info, buffer, size);
        }

        const ReportLayout *layout = FindLayout(pad.model, IsPair(), reportId);
        if (layout == nullptr)
            return Status::NothingTodo;

        if (size < ReportSize)
            return Status::UnexpectedData;

        for (const ButtonBit &button : layout->buttons)
            m_state.buttons[button.pin] = (buffer[button.offset] & button.mask) != 0;

        for (const StickField &stick : layout->sticks)
        {
            float &x = m_state.analog[stick.x];
            float &y = m_state.analog[stick.y];
            ParseStick(buffer + stick.offset, pad.sticks[stick.calibration], &x, &y);
            Rotate(layout->turn, x, y);
        }

        if (layout->motion)
        {
            NormalizedMotion &motion = m_state.motion;

            const uint8_t *accel = buffer + AccelOffset;
            motion.accel[0] = ReadInt16(accel) * AccelScale;
            motion.accel[1] = ReadInt16(accel + 4) * AccelScale;
            motion.accel[2] = -ReadInt16(accel + 2) * AccelScale;
            Rotate(layout->turn, motion.accel[0], motion.accel[2]);

            const uint8_t *gyro = buffer + GyroOffset;
            motion.gyro[0] = ReadInt16(gyro) * GyroScale - pad.gyroBias[0];
            motion.gyro[1] = ReadInt16(gyro + 4) * GyroScale - pad.gyroBias[2];
            motion.gyro[2] = -(ReadInt16(gyro + 2) * GyroScale - pad.gyroBias[1]);
            Rotate(layout->turn, motion.gyro[0], motion.gyro[2]);
        }

        *rawData = m_state;
        return Status::Success;
    }

    void Switch2ProController::ParseStick(const uint8_t *data, const StickCalibration &stick, float *x, float *y)
    {
        const int32_t rawX = data[0] | (data[1] & 0x0F) << 8;
        const int32_t rawY = data[1] >> 4 | data[2] << 4;

        *x = Normalize(rawX, stick.x.min, stick.x.max, stick.x.center);
        *y = -Normalize(rawY, stick.y.min, stick.y.max, stick.y.center);
    }

    // SetRumble is only called on a change, and the actuators need the effect repeated.
    Status Switch2ProController::ReadNextBuffer(uint8_t *buffer, size_t *size, uint16_t *input_idx, uint32_t timeout_us)
    {
        if (m_rumble.IsActive() && std::chrono::steady_clock::now() - m_rumbleSentAt >= RumbleRefresh)
        {
            const Status result = SendRumble();
            if (result != Status::Success)
            {
                m_logger->Log(LogLevel::Warning, "Switch2Pro: Rumble not repeated (%s)", ToString(result));
                m_rumble = RumbleValue{};
            }
        }

        return BaseController::ReadNextBuffer(buffer, size, input_idx, timeout_us);
    }

    Status Switch2ProController::SetRumble(uint16_t input_idx, const RumbleValue &rumble)
    {
        if (input_idx != 0)
            return Status::InvalidIndex;

        if (m_outPipe.empty())
            return Status::InvalidEndpoint;

        m_rumble = rumble;
        return SendRumble();
    }

    Status Switch2ProController::SendRumble()
    {
        Status result = Status::Success;
        for (Pad &pad : m_pads)
        {
            const Status sent = SendRumble(pad);
            if (sent != Status::Success)
                result = sent;
        }

        m_rumbleCounter++;
        m_rumbleSentAt = std::chrono::steady_clock::now();
        return result;
    }

    Status Switch2ProController::SendRumble(Pad &pad)
    {
        uint8_t packet[ReportSize]{};

        // A Joy-Con 2 has a single actuator.
        if (pad.model != Model::Pro)
        {
            const RumbleActuator &actuator = !IsPair() ? Strongest(m_rumble) : pad.model == Model::JoyConLeft ? m_rumble.left : m_rumble.right;
            EncodeRumble(packet + RumbleLeftOffset, m_rumbleCounter, actuator, BluetoothRumbleFrames);
            return pad.reportOut->Write(packet, JoyConRumbleSize);
        }

        const bool bluetooth = m_transport == Transport::Bluetooth;
        const int frames = bluetooth ? BluetoothRumbleFrames : 1;

        packet[0] = bluetooth ? 0x00 : RumbleReportId;
        EncodeRumble(packet + RumbleLeftOffset, m_rumbleCounter, m_rumble.left, frames);
        EncodeRumble(packet + RumbleRightOffset, m_rumbleCounter, m_rumble.right, frames);
        return pad.reportOut->Write(packet, bluetooth ? BluetoothRumbleSize : sizeof(packet));
    }

    size_t Switch2ProController::GetMaxInputBufferSize()
    {
        return ReportSize;
    }
} // namespace controllerlib
