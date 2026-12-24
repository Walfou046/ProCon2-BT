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
        constexpr Switch2ProCommand PlayerLed{"09/07 (player 1 LED)", 0x09, 0x07, 8, {0x01}};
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
            PlayerLed,
        };

        // Over Bluetooth, subscribing to a report selects and starts it.
        constexpr Switch2ProCommand BluetoothGreeting[] = {FirstCommand, PlayerLed, FeatureMask};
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

        constexpr struct ReportLayout
        {
            std::span<const ButtonBit> buttons;
            size_t leftStick;
            size_t rightStick;
        } CommonLayout{CommonButtons, 11, 14}, ProLayout{ProButtons, 6, 9};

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
    } // namespace

    Switch2ProController::Switch2ProController(std::unique_ptr<IUSBDevice> &&device, const ControllerConfig &config, std::unique_ptr<ILogger> &&logger, Transport transport)
        : BaseController(std::move(device), config, std::move(logger)),
          m_transport(transport)
    {
    }

    Switch2ProController::~Switch2ProController()
    {
    }

    bool Switch2ProController::IsPairingAdvertisement(std::span<const uint8_t> advertisement)
    {
        // Manufacturer data: Nintendo (0x0553), then the vendor and product ids.
        constexpr uint8_t Signature[] = {0xFF, 0x53, 0x05, 0x01, 0x00, 0x03, 0x7E, 0x05, 0x69, 0x20};
        constexpr ptrdiff_t HostAddressOffset = 13;
        constexpr ptrdiff_t HostAddressSize = 6;

        const auto found = std::search(advertisement.begin(), advertisement.end(), std::begin(Signature), std::end(Signature));
        if (advertisement.end() - found < HostAddressOffset + HostAddressSize)
            return false;

        const auto host = found + HostAddressOffset;
        return std::all_of(host, host + HostAddressSize, [](uint8_t byte) { return byte == 0; });
    }

    Status Switch2ProController::OpenInterfaces()
    {
        Status result = m_device->Open();
        if (result != Status::Success)
            return result;

        for (auto &&interface : m_device->GetInterfaces())
        {
            const uint8_t number = interface->GetDescriptor()->bInterfaceNumber;
            if (number != HidInterfaceNumber && number != CommandInterfaceNumber)
            {
                m_logger->Log(LogLevel::Info, "Switch2Pro: Interface %d left closed", number);
                continue;
            }

            if ((result = interface->Open()) != Status::Success)
            {
                m_logger->Log(LogLevel::Error, "Switch2Pro: Failed to open interface %d (%s)", number, ToString(result));
                return result;
            }

            m_interfaces.push_back(interface.get());

            if ((result = OpenEndpoints(*interface)) != Status::Success)
                return result;
        }

        if (m_inPipe.empty() || m_outPipe.empty() || m_commandIn == nullptr || m_commandOut == nullptr)
        {
            m_logger->Log(LogLevel::Error, "Switch2Pro: Endpoints 0x%02X/0x%02X/0x%02X/0x%02X not all present", ReportInAddress, ReportOutAddress, CommandInAddress, CommandOutAddress);
            return Status::InvalidEndpoint;
        }

        return Status::Success;
    }

    Status Switch2ProController::OpenEndpoints(IUSBInterface &interface)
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
                    m_inPipe.push_back(endpoint);
                else if (address == ReportOutAddress)
                    m_outPipe.push_back(endpoint);
                else if (address == CommandInAddress)
                    m_commandIn = endpoint;
                else
                    m_commandOut = endpoint;
            }
        }

        return Status::Success;
    }

    void Switch2ProController::CloseInterfaces()
    {
        BaseController::CloseInterfaces();
        m_commandIn = nullptr;
        m_commandOut = nullptr;
    }

    /*
        A command left unanswered is logged and the sequence goes on, as in SDL: only the reports
        that follow tell whether the pad started. A write that fails means the pad is gone.
    */
    Status Switch2ProController::Initialize()
    {
        Status result = BaseController::Initialize();
        if (result != Status::Success)
            return result;

        const bool bluetooth = m_transport == Transport::Bluetooth;

        if (bluetooth && (result = SendCommands(BluetoothGreeting)) != Status::Success)
            return result;
        if ((result = ReadStickCalibration()) != Status::Success)
            return result;
        if ((result = ReadGyroBias()) != Status::Success)
            return result;
        if ((result = SendCommands(bluetooth ? std::span<const Switch2ProCommand>(BluetoothStart) : UsbStart)) != Status::Success)
            return result;

        m_logger->Log(LogLevel::Info, "Switch2Pro: Start sequence sent, waiting for reports");
        return Status::Success;
    }

    Status Switch2ProController::SendCommands(std::span<const Switch2ProCommand> commands)
    {
        for (const Switch2ProCommand &command : commands)
        {
            uint8_t reply[MaxReplySize];
            if (SendCommand(command, reply, CommandHeaderSize) == Status::WriteFailed)
                return Status::WriteFailed;
        }

        return Status::Success;
    }

    Status Switch2ProController::ReadStickCalibration()
    {
        constexpr struct
        {
            const char *name;
            uint32_t address;
            size_t offset;
            StickCalibration Switch2ProController::*stick;
            bool user;
        } Sources[] = {
            {"left stick factory calibration", 0x13080, 0x28, &Switch2ProController::m_leftStick, false},
            {"right stick factory calibration", 0x130C0, 0x28, &Switch2ProController::m_rightStick, false},
            {"left stick user calibration", 0x1FC040, sizeof(UserCalibrationMagic), &Switch2ProController::m_leftStick, true},
            {"right stick user calibration", 0x1FC080, sizeof(UserCalibrationMagic), &Switch2ProController::m_rightStick, true},
        };

        for (const auto &source : Sources)
        {
            uint8_t block[FlashBlockSize];
            const Status result = ReadFlashBlock(source.name, source.address, block);
            if (result == Status::WriteFailed)
                return result;

            // Most pads were never calibrated by their user.
            if (result == Status::Success && source.user && std::memcmp(block, UserCalibrationMagic, sizeof(UserCalibrationMagic)) != 0)
                continue;

            if (result != Status::Success || !ParseStickCalibration(block + source.offset, &(this->*source.stick)))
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
    Status Switch2ProController::ReadGyroBias()
    {
        uint8_t block[FlashBlockSize];
        const Status result = ReadFlashBlock("gyro calibration", GyroCalibrationAddress, block);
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

        std::memcpy(m_gyroBias, bias, sizeof(m_gyroBias));
        return Status::Success;
    }

    Status Switch2ProController::ReadFlashBlock(const char *name, uint32_t address, uint8_t (&block)[FlashBlockSize])
    {
        const uint8_t addressBytes[4] = {static_cast<uint8_t>(address), static_cast<uint8_t>(address >> 8), static_cast<uint8_t>(address >> 16), static_cast<uint8_t>(address >> 24)};
        const Switch2ProCommand command = m_transport == Transport::Bluetooth
                                              ? Switch2ProCommand{name, 0x02, 0x04, 8, {FlashBlockSize, 0x7E, 0x00, 0x00, addressBytes[0], addressBytes[1], addressBytes[2], addressBytes[3]}}
                                              : Switch2ProCommand{name, 0x02, 0x01, 8, {0x00, 0x00, 0x00, 0x00, addressBytes[0], addressBytes[1], addressBytes[2], addressBytes[3]}};

        uint8_t reply[MaxReplySize];
        const Status result = SendCommand(command, reply, sizeof(reply));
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

    Status Switch2ProController::SendCommand(const Switch2ProCommand &command, uint8_t (&reply)[MaxReplySize], size_t expectedSize)
    {
        uint8_t packet[CommandHeaderSize + sizeof(command.data)]{command.id, DirectionRequest, static_cast<uint8_t>(m_transport), command.subcommand, 0x00, command.dataSize};
        std::memcpy(packet + CommandHeaderSize, command.data, command.dataSize);

        Status result = m_commandOut->Write(packet, CommandHeaderSize + command.dataSize);
        if (result != Status::Success)
        {
            m_logger->Log(LogLevel::Error, "Switch2Pro: %s: not sent (%s)", command.name, ToString(result));
            return Status::WriteFailed;
        }

        size_t receivedSize = 0;
        result = ReadReply(command, reply, expectedSize, &receivedSize);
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
    Status Switch2ProController::ReadReply(const Switch2ProCommand &command, uint8_t (&reply)[MaxReplySize], size_t expectedSize, size_t *receivedSize)
    {
        const uint64_t timeout_us = m_transport == Transport::Bluetooth ? BluetoothReplyTimeoutUs : UsbReplyTimeoutUs;
        size_t received = 0;

        for (int packet = 0; packet < MaxPacketsPerReply; packet++)
        {
            size_t size = sizeof(reply) - received;
            const Status result = m_commandIn->Read(reply + received, &size, timeout_us);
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

    Status Switch2ProController::ParseData(uint8_t *buffer, size_t size, RawInputData *rawData, uint16_t *input_idx)
    {
        *input_idx = 0;

        if (size < 1)
            return Status::UnexpectedData;

        const uint8_t reportId = buffer[0];
        if (!m_seenReportIds.test(reportId))
        {
            m_seenReportIds.set(reportId);
            m_logger->Log(LogLevel::Info, "Switch2Pro: First report 0x%02X (%d bytes)", reportId, static_cast<int>(size));
            m_logger->LogBuffer(LogLevel::Info, buffer, size);
        }

        if (reportId != ReportIdCommon && reportId != ReportIdPro)
            return Status::NothingTodo;

        if (size < ReportSize)
            return Status::UnexpectedData;

        // The pad can keep sending 0x09 for a while after accepting 0x05.
        const ReportLayout &layout = reportId == ReportIdCommon ? CommonLayout : ProLayout;

        for (const ButtonBit &button : layout.buttons)
            rawData->buttons[button.pin] = (buffer[button.offset] & button.mask) != 0;

        ParseStick(buffer + layout.leftStick, m_leftStick, &rawData->analog[AnalogAxis::X], &rawData->analog[AnalogAxis::Y]);
        ParseStick(buffer + layout.rightStick, m_rightStick, &rawData->analog[AnalogAxis::Z], &rawData->analog[AnalogAxis::Rz]);

        // Report 0x09 packs its motion samples in an undocumented format.
        if (reportId == ReportIdCommon)
        {
            const uint8_t *accel = buffer + AccelOffset;
            rawData->motion.accel[0] = ReadInt16(accel) * AccelScale;
            rawData->motion.accel[1] = ReadInt16(accel + 4) * AccelScale;
            rawData->motion.accel[2] = -ReadInt16(accel + 2) * AccelScale;

            const uint8_t *gyro = buffer + GyroOffset;
            rawData->motion.gyro[0] = ReadInt16(gyro) * GyroScale - m_gyroBias[0];
            rawData->motion.gyro[1] = ReadInt16(gyro + 4) * GyroScale - m_gyroBias[2];
            rawData->motion.gyro[2] = -(ReadInt16(gyro + 2) * GyroScale - m_gyroBias[1]);
        }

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
        const bool bluetooth = m_transport == Transport::Bluetooth;
        const int frames = bluetooth ? BluetoothRumbleFrames : 1;

        uint8_t packet[ReportSize]{};
        packet[0] = bluetooth ? 0x00 : RumbleReportId;
        EncodeRumble(packet + RumbleLeftOffset, m_rumbleCounter, m_rumble.left, frames);
        EncodeRumble(packet + RumbleRightOffset, m_rumbleCounter, m_rumble.right, frames);

        m_rumbleCounter++;
        m_rumbleSentAt = std::chrono::steady_clock::now();
        return m_outPipe[0]->Write(packet, bluetooth ? BluetoothRumbleSize : sizeof(packet));
    }

    size_t Switch2ProController::GetMaxInputBufferSize()
    {
        return ReportSize;
    }
} // namespace controllerlib
