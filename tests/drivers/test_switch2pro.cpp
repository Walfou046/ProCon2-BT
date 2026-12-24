#include <gtest/gtest.h>

#include "config_handler.h"
#include "drivers/Switch2ProController.h"
#include "StdFileManager.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <vector>

using namespace controllerlib;

#ifndef CONFIG_FULLPATH_PROJECT
    #define CONFIG_FULLPATH_PROJECT "../../src/app/config.ini"
#endif

namespace
{
    using Bytes = std::vector<uint8_t>;

    constexpr size_t PacketSize = 64;

    // The factory calibration in memory_layout.md.
    const Bytes LeftCalibration{0xB3, 0x67, 0x83, 0x2E, 0x66, 0x5E, 0x3A, 0x06, 0x5F};
    const Bytes RightCalibration{0x2C, 0x08, 0x84, 0xD1, 0x65, 0x63, 0x2A, 0x26, 0x62};

    class FakeEndpoint : public IUSBEndpoint
    {
    public:
        explicit FakeEndpoint(uint8_t address)
        {
            m_descriptor.bEndpointAddress = address;
            m_descriptor.wMaxPacketSize = PacketSize;
        }

        Status Open(int) override
        {
            opened = true;
            return Status::Success;
        }
        void Close() override {}

        Status Write(const uint8_t *buffer, size_t size) override
        {
            if (failWrites)
                return Status::WriteFailed;

            writes.emplace_back(buffer, buffer + size);
            if (onWrite)
                onWrite(writes.back());
            return Status::Success;
        }

        Status Read(uint8_t *buffer, size_t *size, uint64_t) override
        {
            readCount++;
            if (reads.empty())
                return Status::Timeout;

            const Bytes next = reads.front();
            reads.pop_front();
            *size = std::min(*size, next.size());
            std::memcpy(buffer, next.data(), *size);
            return Status::Success;
        }

        Direction GetDirection() override { return (m_descriptor.bEndpointAddress & 0x80) ? USB_ENDPOINT_IN : USB_ENDPOINT_OUT; }
        EndpointDescriptor *GetDescriptor() override { return &m_descriptor; }

        std::function<void(const Bytes &)> onWrite;
        std::vector<Bytes> writes;
        std::deque<Bytes> reads;
        int readCount = 0;
        bool opened = false;
        bool failWrites = false;

    private:
        EndpointDescriptor m_descriptor{};
    };

    class FakeInterface : public IUSBInterface
    {
    public:
        FakeInterface(uint8_t number, const std::vector<uint8_t> &addresses)
        {
            m_descriptor.bInterfaceNumber = number;
            for (uint8_t address : addresses)
                endpoints.push_back(std::make_unique<FakeEndpoint>(address));
        }

        Status Open() override
        {
            opened = true;
            return Status::Success;
        }
        void Close() override {}

        Status ControlTransferInput(uint8_t, uint8_t, uint16_t, uint16_t, void *, uint16_t *) override { return Status::NotImplemented; }
        Status ControlTransferOutput(uint8_t, uint8_t, uint16_t, uint16_t, const void *, uint16_t) override { return Status::NotImplemented; }

        IUSBEndpoint *GetEndpoint(IUSBEndpoint::Direction direction, uint8_t index) override
        {
            for (auto &endpoint : endpoints)
            {
                if (endpoint->GetDirection() == direction && index-- == 0)
                    return endpoint.get();
            }
            return nullptr;
        }
        InterfaceDescriptor *GetDescriptor() override { return &m_descriptor; }

        std::vector<std::unique_ptr<FakeEndpoint>> endpoints;
        bool opened = false;

    private:
        InterfaceDescriptor m_descriptor{};
    };

    class FakePad : public IUSBDevice
    {
    public:
        explicit FakePad(const std::vector<uint8_t> &interfaceOrder)
        {
            m_vendorID = Switch2ProController::VendorId;
            m_productID = Switch2ProController::ProductId;

            for (uint8_t number : interfaceOrder)
            {
                const std::vector<uint8_t> addresses = number == 0   ? std::vector<uint8_t>{0x81, 0x01}
                                                       : number == 1 ? std::vector<uint8_t>{0x02, 0x82}
                                                       : number == 3 ? std::vector<uint8_t>{0x03}
                                                       : number == 4 ? std::vector<uint8_t>{0x83}
                                                                     : std::vector<uint8_t>{};
                m_interfaces.push_back(std::make_unique<FakeInterface>(number, addresses));
            }

            for (auto &interface : m_interfaces)
            {
                for (auto &endpoint : static_cast<FakeInterface *>(interface.get())->endpoints)
                    byAddress[endpoint->GetDescriptor()->bEndpointAddress] = endpoint.get();
            }

            if (byAddress.count(0x02) != 0)
                byAddress[0x02]->onWrite = [this](const Bytes &command) { Answer(command); };

            flash[0x13080] = Bytes(0x28, 0x00);
            flash[0x13080].insert(flash[0x13080].end(), LeftCalibration.begin(), LeftCalibration.end());
            flash[0x130C0] = Bytes(0x28, 0x00);
            flash[0x130C0].insert(flash[0x130C0].end(), RightCalibration.begin(), RightCalibration.end());
        }

        Status Open() override { return Status::Success; }
        void Close() override {}

        FakeInterface &Interface(uint8_t number)
        {
            for (auto &interface : m_interfaces)
            {
                if (interface->GetDescriptor()->bInterfaceNumber == number)
                    return *static_cast<FakeInterface *>(interface.get());
            }
            throw std::out_of_range("interface");
        }

        FakeEndpoint &Endpoint(uint8_t address) { return *byAddress.at(address); }

        std::map<uint8_t, FakeEndpoint *> byAddress;
        std::map<uint32_t, Bytes> flash;
        bool answers = true;

    private:
        void Answer(const Bytes &command)
        {
            if (!answers)
                return;

            Bytes reply{command[0], 0x01, 0x00, command[3], 0x10, 0x78, 0x00, 0x00};
            if (command[0] == 0x02 && command[3] == 0x01)
            {
                const uint32_t address = command[12] | command[13] << 8 | command[14] << 16 | command[15] << 24;
                Bytes block = flash.count(address) != 0 ? flash[address] : Bytes{};
                block.resize(0x40, 0xFF);

                reply.insert(reply.end(), {0x40, 0x00, 0x00, 0x00});
                reply.insert(reply.end(), command.begin() + 12, command.begin() + 16);
                reply.insert(reply.end(), block.begin(), block.end());
            }

            for (size_t offset = 0; offset < reply.size(); offset += PacketSize)
                byAddress[0x82]->reads.emplace_back(reply.begin() + offset, reply.begin() + std::min(offset + PacketSize, reply.size()));
        }
    };

    struct LogRecord
    {
        std::vector<std::string> errors;
        std::vector<std::string> warnings;
        std::vector<Bytes> buffers;
    };

    class RecordingLogger : public ILogger
    {
    public:
        explicit RecordingLogger(LogRecord &record) : m_record(record) {}

        void Log(LogLevel level, const char *format, ...) override
        {
            char line[256];
            va_list args;
            va_start(args, format);
            vsnprintf(line, sizeof(line), format, args);
            va_end(args);

            if (level == LogLevel::Error)
                m_record.errors.push_back(line);
            else if (level == LogLevel::Warning)
                m_record.warnings.push_back(line);
        }
        void LogBuffer(LogLevel, const uint8_t *buffer, size_t size) override { m_record.buffers.emplace_back(buffer, buffer + size); }
        bool IsEnabled(LogLevel) override { return false; }

    private:
        LogRecord &m_record;
    };

    struct Fixture
    {
        explicit Fixture(const std::vector<uint8_t> &interfaceOrder = {0, 1, 2, 3, 4})
        {
            auto device = std::make_unique<FakePad>(interfaceOrder);
            pad = device.get();
            controller = std::make_unique<Switch2ProController>(std::move(device), ControllerConfig{}, std::make_unique<RecordingLogger>(log));
        }

        LogRecord log;
        FakePad *pad;
        std::unique_ptr<Switch2ProController> controller;
    };

    Bytes Report(uint8_t id, size_t size = PacketSize)
    {
        Bytes report(size, 0x00);
        report[0] = id;
        return report;
    }

    bool Contains(const std::vector<Bytes> &buffers, const Bytes &wanted)
    {
        return std::find(buffers.begin(), buffers.end(), wanted) != buffers.end();
    }
} // namespace

TEST(Controller, test_switch2pro_opens_only_the_hid_and_command_interfaces)
{
    Fixture fixture;

    ASSERT_EQ(fixture.controller->Initialize(), Status::Success);

    EXPECT_TRUE(fixture.pad->Interface(0).opened);
    EXPECT_TRUE(fixture.pad->Interface(1).opened);
    for (uint8_t number : {2, 3, 4})
        EXPECT_FALSE(fixture.pad->Interface(number).opened) << "audio interface " << int(number);
    EXPECT_FALSE(fixture.pad->Endpoint(0x03).opened);
    EXPECT_FALSE(fixture.pad->Endpoint(0x83).opened);
}

TEST(Controller, test_switch2pro_start_sequence)
{
    const std::vector<Bytes> expected{
        {0x02, 0x91, 0x00, 0x01, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x30, 0x01, 0x00},
        {0x02, 0x91, 0x00, 0x01, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC0, 0x30, 0x01, 0x00},
        {0x02, 0x91, 0x00, 0x01, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0xC0, 0x1F, 0x00},
        {0x02, 0x91, 0x00, 0x01, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0xC0, 0x1F, 0x00},
        {0x07, 0x91, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00},
        {0x0C, 0x91, 0x00, 0x02, 0x00, 0x04, 0x00, 0x00, 0x27, 0x00, 0x00, 0x00},
        {0x11, 0x91, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00},
        {0x0A, 0x91, 0x00, 0x08, 0x00, 0x14, 0x00, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x35, 0x00, 0x46, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
        {0x0C, 0x91, 0x00, 0x04, 0x00, 0x04, 0x00, 0x00, 0x27, 0x00, 0x00, 0x00},
        {0x01, 0x91, 0x00, 0x0C, 0x00, 0x00, 0x00, 0x00},
        {0x01, 0x91, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00},
        {0x03, 0x91, 0x00, 0x0A, 0x00, 0x04, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00},
        {0x03, 0x91, 0x00, 0x0D, 0x00, 0x08, 0x00, 0x00, 0x01, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF},
        {0x09, 0x91, 0x00, 0x07, 0x00, 0x08, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
    };

    // usb:hs does not promise an interface order, so the endpoints have to be found by address.
    for (const std::vector<uint8_t> &order : {std::vector<uint8_t>{0, 1}, std::vector<uint8_t>{1, 0}, std::vector<uint8_t>{4, 3, 2, 1, 0}})
    {
        Fixture fixture(order);

        ASSERT_EQ(fixture.controller->Initialize(), Status::Success);

        EXPECT_EQ(fixture.pad->Endpoint(0x02).writes, expected);
        EXPECT_TRUE(fixture.pad->Endpoint(0x01).writes.empty());
        EXPECT_TRUE(fixture.log.errors.empty());
        EXPECT_TRUE(fixture.log.warnings.empty());
    }
}

TEST(Controller, test_switch2pro_never_sends_a_command_that_writes_to_the_pad)
{
    Fixture fixture;

    ASSERT_EQ(fixture.controller->Initialize(), Status::Success);

    const std::map<uint8_t, std::vector<uint8_t>> forbidden{{0x02, {0x02, 0x03, 0x05}}, {0x03, {0x07, 0x08, 0x09}}, {0x06, {0x02, 0x03}}};
    for (const Bytes &command : fixture.pad->Endpoint(0x02).writes)
    {
        EXPECT_NE(command[0], 0x0D);
        if (forbidden.count(command[0]) != 0)
        {
            const std::vector<uint8_t> &subcommands = forbidden.at(command[0]);
            EXPECT_EQ(std::count(subcommands.begin(), subcommands.end(), command[3]), 0) << int(command[0]) << "/" << int(command[3]);
        }
    }
}

TEST(Controller, test_switch2pro_reads_the_calibration_across_two_packets)
{
    Fixture fixture;

    ASSERT_EQ(fixture.controller->Initialize(), Status::Success);

    EXPECT_TRUE(Contains(fixture.log.buffers, LeftCalibration));
    EXPECT_TRUE(Contains(fixture.log.buffers, RightCalibration));
    EXPECT_TRUE(Contains(fixture.log.buffers, Bytes(11, 0xFF)));
    EXPECT_TRUE(fixture.pad->Endpoint(0x82).reads.empty());
}

TEST(Controller, test_switch2pro_skips_a_packet_that_is_not_the_reply)
{
    Fixture fixture;
    fixture.pad->Endpoint(0x82).reads.push_back({0x0B, 0x01, 0x00, 0x03, 0x10, 0x78, 0x00, 0x00});
    fixture.pad->Endpoint(0x82).reads.push_back({0x02});

    ASSERT_EQ(fixture.controller->Initialize(), Status::Success);

    EXPECT_EQ(fixture.log.warnings.size(), 2u);
    EXPECT_TRUE(fixture.log.errors.empty());
    EXPECT_TRUE(Contains(fixture.log.buffers, LeftCalibration));
}

TEST(Controller, test_switch2pro_refuses_a_flash_reply_for_another_address)
{
    Fixture fixture;
    Bytes first{0x02, 0x01, 0x00, 0x01, 0x10, 0x78, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x30, 0x01, 0x00};
    first.resize(PacketSize, 0xAB);
    fixture.pad->Endpoint(0x82).reads.push_back(first);
    fixture.pad->Endpoint(0x82).reads.push_back(Bytes(16, 0xAB));

    ASSERT_EQ(fixture.controller->Initialize(), Status::Success);

    EXPECT_FALSE(fixture.log.errors.empty());
    EXPECT_FALSE(Contains(fixture.log.buffers, Bytes(9, 0xAB)));
}

TEST(Controller, test_switch2pro_silent_pad_still_gets_the_whole_sequence)
{
    Fixture fixture;
    fixture.pad->answers = false;

    EXPECT_EQ(fixture.controller->Initialize(), Status::Success);

    EXPECT_EQ(fixture.pad->Endpoint(0x02).writes.size(), 14u);
    EXPECT_EQ(fixture.log.errors.size(), 14u);
}

TEST(Controller, test_switch2pro_start_fails_when_a_command_cannot_be_sent)
{
    Fixture fixture;
    fixture.pad->Endpoint(0x02).failWrites = true;

    EXPECT_EQ(fixture.controller->Initialize(), Status::WriteFailed);
}

TEST(Controller, test_switch2pro_start_fails_without_the_command_interface)
{
    Fixture fixture({0});

    EXPECT_EQ(fixture.controller->Initialize(), Status::InvalidEndpoint);
}

TEST(Controller, test_switch2pro_polling_never_reads_the_command_endpoint)
{
    Fixture fixture({1, 0});
    ASSERT_EQ(fixture.controller->Initialize(), Status::Success);

    FakeEndpoint &commandIn = fixture.pad->Endpoint(0x82);
    const int readsAfterStart = commandIn.readCount;

    for (int i = 0; i < 5; i++)
    {
        fixture.pad->Endpoint(0x81).reads.push_back(Report(0x05));

        NormalizedButtonData data;
        uint16_t inputIdx = 7;
        EXPECT_EQ(fixture.controller->ReadInput(&data, &inputIdx, 1000), Status::Success);
        EXPECT_EQ(inputIdx, 0);
    }

    EXPECT_EQ(commandIn.readCount, readsAfterStart);
}

TEST(Controller, test_switch2pro_report_ids_and_sizes)
{
    Fixture fixture;
    RawInputData rawData;
    uint16_t inputIdx = 0;

    const auto parse = [&](Bytes report)
    { return fixture.controller->ParseData(report.data(), report.size(), &rawData, &inputIdx); };

    EXPECT_EQ(parse(Report(0x05)), Status::Success);
    EXPECT_EQ(parse(Report(0x09)), Status::Success);
    EXPECT_EQ(parse(Report(0x07)), Status::NothingTodo);
    EXPECT_EQ(parse(Report(0x30)), Status::NothingTodo);
    EXPECT_EQ(parse(Report(0x05, 63)), Status::UnexpectedData);
    EXPECT_EQ(parse(Report(0x09, 1)), Status::UnexpectedData);

    uint8_t nothing = 0;
    EXPECT_EQ(fixture.controller->ParseData(&nothing, 0, &rawData, &inputIdx), Status::UnexpectedData);
}

TEST(Controller, test_switch2pro_shipped_profile)
{
    ControllerConfig config;
    syscon::StdFileManager fileManager;
    ::syscon::config::Initialize(fileManager);
    ASSERT_EQ(::syscon::config::LoadControllerConfig(CONFIG_FULLPATH_PROJECT, &config, Switch2ProController::VendorId, Switch2ProController::ProductId, false, ""), 0);

    EXPECT_EQ(config.driver, "switch2pro");

    const std::vector<std::pair<GamepadButton, PinId>> pins{
        {GamepadButton::B, PinId{1}},
        {GamepadButton::A, PinId{2}},
        {GamepadButton::Y, PinId{3}},
        {GamepadButton::X, PinId{4}},
        {GamepadButton::R, PinId{5}},
        {GamepadButton::ZR, PinId{6}},
        {GamepadButton::PLUS, PinId{7}},
        {GamepadButton::RSTICK_CLICK, PinId{8}},
        {GamepadButton::L, PinId{9}},
        {GamepadButton::ZL, PinId{10}},
        {GamepadButton::MINUS, PinId{11}},
        {GamepadButton::LSTICK_CLICK, PinId{12}},
        {GamepadButton::HOME, PinId{13}},
        {GamepadButton::CAPTURE, PinId{14}},
        {GamepadButton::DPAD_UP, DPAD_UP_BUTTON_ID},
        {GamepadButton::DPAD_DOWN, DPAD_DOWN_BUTTON_ID},
        {GamepadButton::DPAD_LEFT, DPAD_LEFT_BUTTON_ID},
        {GamepadButton::DPAD_RIGHT, DPAD_RIGHT_BUTTON_ID},
    };
    for (const auto &[button, pin] : pins)
    {
        EXPECT_TRUE(config.buttonsPin[button][0] == pin);
        EXPECT_TRUE(config.buttonsPin[button][1] == PinId{});
    }
}
