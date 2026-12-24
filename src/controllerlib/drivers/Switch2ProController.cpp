#include "drivers/Switch2ProController.h"
#include <algorithm>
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
        constexpr uint8_t ReportInAddress = 0x81;
        constexpr uint8_t ReportOutAddress = 0x01;
        constexpr uint8_t CommandInAddress = 0x82;
        constexpr uint8_t CommandOutAddress = 0x02;

        constexpr uint8_t ReportIdCommon = 0x05;
        constexpr uint8_t ReportIdPro = 0x09;
        constexpr size_t ReportSize = 64;

        constexpr size_t CommandHeaderSize = 8;
        constexpr uint8_t DirectionRequest = 0x91;
        constexpr uint8_t DirectionReply = 0x01;
        constexpr uint64_t ReplyTimeoutUs = 100 * 1000;
        constexpr int MaxPacketsPerReply = 4;

        constexpr size_t FlashAddressOffset = 0x0C;
        constexpr size_t FlashDataOffset = 0x10;

        // Buttons, sticks, motion and rumble.
        constexpr uint8_t Features = 0x27;

        /*
            Order and bytes from SDL_hidapi_switch2.c (SDL, zlib license, Copyright (C) Sam
            Lantinga), which names several of them "unknown purpose". The pad stays silent until
            03/0D. SDL picks report 0x09; 0x05 carries the motion samples uncompressed.

            Never add 02/02, 02/03, 02/05, 03/07-09, 06/02, 06/03 or any 0D/xx here: they write
            the pad's flash, its pairing or its firmware.
        */
        constexpr Switch2ProCommand StartSequence[] = {
            {"07/01 (unknown)", 0x07, 0x01, 0, {}},
            {"0C/02 (feature mask)", 0x0C, 0x02, 4, {Features}},
            {"11/01 (unknown)", 0x11, 0x01, 0, {}},
            {"0A/08 (rumble data)", 0x0A, 0x08, 20, {0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x35, 0x00, 0x46}},
            {"0C/04 (enable features)", 0x0C, 0x04, 4, {Features}},
            {"01/0C (unknown)", 0x01, 0x0C, 0, {}},
            {"01/01 (enable rumble)", 0x01, 0x01, 0, {}},
            {"03/0A (select report)", 0x03, 0x0A, 4, {ReportIdCommon}},
            {"03/0D (start reports)", 0x03, 0x0D, 8, {0x01, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}},
            {"09/07 (player 1 LED)", 0x09, 0x07, 8, {0x01}},
        };

        constexpr struct
        {
            const char *name;
            uint32_t address;
            size_t offset;
            size_t size;
        } CalibrationBlocks[] = {
            {"left stick factory calibration", 0x13080, 0x28, 9},
            {"right stick factory calibration", 0x130C0, 0x28, 9},
            {"left stick user calibration", 0x1FC040, 0, 11},
            {"right stick user calibration", 0x1FC080, 0, 11},
        };
    } // namespace

    Switch2ProController::Switch2ProController(std::unique_ptr<IUSBDevice> &&device, const ControllerConfig &config, std::unique_ptr<ILogger> &&logger)
        : BaseController(std::move(device), config, std::move(logger))
    {
    }

    Switch2ProController::~Switch2ProController()
    {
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

        for (const auto &calibration : CalibrationBlocks)
        {
            uint8_t block[FlashBlockSize];
            result = ReadFlashBlock(calibration.name, calibration.address, block);
            if (result == Status::WriteFailed)
                return result;
            if (result != Status::Success)
                continue;

            m_logger->Log(LogLevel::Info, "Switch2Pro: %s:", calibration.name);
            m_logger->LogBuffer(LogLevel::Info, block + calibration.offset, calibration.size);
        }

        int answered = 0;
        for (const Switch2ProCommand &command : StartSequence)
        {
            uint8_t reply[FlashReplySize];
            result = SendCommand(command, reply, CommandHeaderSize);
            if (result == Status::WriteFailed)
                return result;
            if (result == Status::Success)
                answered++;
        }

        m_logger->Log(LogLevel::Info, "Switch2Pro: Start sequence sent (%d/%d answered), waiting for reports", answered, static_cast<int>(std::size(StartSequence)));
        return Status::Success;
    }

    Status Switch2ProController::ReadFlashBlock(const char *name, uint32_t address, uint8_t (&block)[FlashBlockSize])
    {
        const uint8_t addressBytes[4] = {static_cast<uint8_t>(address), static_cast<uint8_t>(address >> 8), static_cast<uint8_t>(address >> 16), static_cast<uint8_t>(address >> 24)};
        const Switch2ProCommand command{name, 0x02, 0x01, 8, {0x00, 0x00, 0x00, 0x00, addressBytes[0], addressBytes[1], addressBytes[2], addressBytes[3]}};

        uint8_t reply[FlashReplySize];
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

    Status Switch2ProController::SendCommand(const Switch2ProCommand &command, uint8_t (&reply)[FlashReplySize], size_t expectedSize)
    {
        uint8_t packet[CommandHeaderSize + sizeof(command.data)]{command.id, DirectionRequest, 0x00, command.subcommand, 0x00, command.dataSize};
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

    // Each read returns one USB packet; a flash block needs two.
    Status Switch2ProController::ReadReply(const Switch2ProCommand &command, uint8_t (&reply)[FlashReplySize], size_t expectedSize, size_t *receivedSize)
    {
        size_t received = 0;

        for (int packet = 0; packet < MaxPacketsPerReply; packet++)
        {
            size_t size = sizeof(reply) - received;
            const Status result = m_commandIn->Read(reply + received, &size, ReplyTimeoutUs);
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
        (void)rawData;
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

        // The pad can keep sending 0x09 for a while after accepting 0x05.
        if (size < ReportSize)
            return Status::UnexpectedData;

        return Status::Success;
    }

    size_t Switch2ProController::GetMaxInputBufferSize()
    {
        return ReportSize;
    }
} // namespace controllerlib
