#include <gtest/gtest.h>

#include "config_handler.h"
#include "drivers/Switch2ProController.h"
#include "StdFileManager.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <thread>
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

    // The gyro calibration in memory_layout.md: 26.5 (temperature), -0.0143, -0.0050, 0.0000.
    const Bytes GyroCalibration{0x3B, 0xE0, 0xD3, 0x41, 0xC6, 0x60, 0x6A, 0xBC, 0x4D, 0xD7, 0xA2, 0xBB, 0x71, 0x1E, 0xDD, 0x37};

    // A pad at rest, held upright: received over Bluetooth, without the report id.
    const Bytes RestReport{0xb2, 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xee, 0xe7, 0x84, 0xb8, 0xb8, 0x80,
                           0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x9a,
                           0x0d, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x08, 0x67, 0x01, 0x00, 0xf6, 0xff,
                           0xd4, 0xfd, 0xd2, 0x0f, 0xbf, 0x00, 0xf1, 0xff, 0x1f, 0x00, 0xee, 0xff, 0x00, 0x00, 0x00};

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
            flash[0x13040] = GyroCalibration;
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

            const bool bluetooth = command[2] == 0x01;
            Bytes reply{command[0], 0x01, command[2], command[3], 0x10, 0x78, 0x00, 0x00};
            if (command[0] == 0x02 && command[3] == (bluetooth ? 0x04 : 0x01))
            {
                const uint32_t address = command[12] | command[13] << 8 | command[14] << 16 | command[15] << 24;
                Bytes block = flash.count(address) != 0 ? flash[address] : Bytes{};
                block.resize(0x40, 0xFF);

                reply.insert(reply.end(), {0x40, 0x00, 0x00, 0x00});
                reply.insert(reply.end(), command.begin() + 12, command.begin() + 16);
                reply.insert(reply.end(), block.begin(), block.end());
            }

            const size_t packetSize = bluetooth ? reply.size() : PacketSize;
            for (size_t offset = 0; offset < reply.size(); offset += packetSize)
                byAddress[0x82]->reads.emplace_back(reply.begin() + offset, reply.begin() + std::min(offset + packetSize, reply.size()));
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
        explicit Fixture(const std::vector<uint8_t> &interfaceOrder = {0, 1, 2, 3, 4}, Switch2ProController::Transport transport = Switch2ProController::Transport::Usb)
        {
            auto device = std::make_unique<FakePad>(interfaceOrder);
            pad = device.get();
            controller = std::make_unique<Switch2ProController>(std::move(device), ControllerConfig{}, std::make_unique<RecordingLogger>(log), transport);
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

    struct BluetoothFixture : Fixture
    {
        BluetoothFixture() : Fixture({0, 1}, Switch2ProController::Transport::Bluetooth) {}
    };

    void SetStick(Bytes &report, size_t offset, int x, int y)
    {
        report[offset] = x & 0xFF;
        report[offset + 1] = (x >> 8) | (y & 0x0F) << 4;
        report[offset + 2] = y >> 4;
    }

    RawInputData Parse(Fixture &fixture, Bytes report)
    {
        RawInputData rawData;
        uint16_t inputIdx = 0;
        EXPECT_EQ(fixture.controller->ParseData(report.data(), report.size(), &rawData, &inputIdx), Status::Success);
        return rawData;
    }

    std::vector<size_t> PressedPins(const RawInputData &rawData)
    {
        std::vector<size_t> pressed;
        for (uint8_t pin = 0; pin < MaxPinCount; pin++)
        {
            if (rawData.buttons[PinId{pin}])
                pressed.push_back(pin);
        }
        return pressed;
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
        {0x02, 0x91, 0x00, 0x01, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x30, 0x01, 0x00},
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

// The order and bytes that started a real pad (firmware 23.0.1); the reads now ask for whole blocks, as the console does.
TEST(Controller, test_switch2pro_bluetooth_start_sequence)
{
    const std::vector<Bytes> expected{
        {0x07, 0x91, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00},
        {0x09, 0x91, 0x01, 0x07, 0x00, 0x08, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
        {0x0C, 0x91, 0x01, 0x02, 0x00, 0x04, 0x00, 0x00, 0x27, 0x00, 0x00, 0x00},
        {0x02, 0x91, 0x01, 0x04, 0x00, 0x08, 0x00, 0x00, 0x40, 0x7E, 0x00, 0x00, 0x80, 0x30, 0x01, 0x00},
        {0x02, 0x91, 0x01, 0x04, 0x00, 0x08, 0x00, 0x00, 0x40, 0x7E, 0x00, 0x00, 0xC0, 0x30, 0x01, 0x00},
        {0x02, 0x91, 0x01, 0x04, 0x00, 0x08, 0x00, 0x00, 0x40, 0x7E, 0x00, 0x00, 0x40, 0xC0, 0x1F, 0x00},
        {0x02, 0x91, 0x01, 0x04, 0x00, 0x08, 0x00, 0x00, 0x40, 0x7E, 0x00, 0x00, 0x80, 0xC0, 0x1F, 0x00},
        {0x02, 0x91, 0x01, 0x04, 0x00, 0x08, 0x00, 0x00, 0x40, 0x7E, 0x00, 0x00, 0x40, 0x30, 0x01, 0x00},
        {0x0A, 0x91, 0x01, 0x08, 0x00, 0x14, 0x00, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x35, 0x00, 0x46, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
        {0x0C, 0x91, 0x01, 0x04, 0x00, 0x04, 0x00, 0x00, 0x27, 0x00, 0x00, 0x00},
    };

    BluetoothFixture fixture;
    ASSERT_EQ(fixture.controller->Initialize(), Status::Success);

    EXPECT_EQ(fixture.pad->Endpoint(0x02).writes, expected);
    EXPECT_TRUE(fixture.pad->Endpoint(0x01).writes.empty());
    EXPECT_TRUE(fixture.log.errors.empty());
    EXPECT_TRUE(fixture.log.warnings.empty());
}

TEST(Controller, test_switch2pro_never_sends_a_command_that_writes_to_the_pad)
{
    Fixture usb;
    BluetoothFixture bluetooth;
    ASSERT_EQ(usb.controller->Initialize(), Status::Success);
    ASSERT_EQ(bluetooth.controller->Initialize(), Status::Success);

    std::vector<Bytes> commands = usb.pad->Endpoint(0x02).writes;
    const std::vector<Bytes> &overBluetooth = bluetooth.pad->Endpoint(0x02).writes;
    commands.insert(commands.end(), overBluetooth.begin(), overBluetooth.end());

    const std::map<uint8_t, std::vector<uint8_t>> forbidden{{0x02, {0x02, 0x03, 0x05}}, {0x03, {0x07, 0x08, 0x09}}, {0x06, {0x02, 0x03}}};
    for (const Bytes &command : commands)
    {
        EXPECT_NE(command[0], 0x0D);
        EXPECT_NE(command[0], 0x15);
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
    EXPECT_TRUE(fixture.log.warnings.empty());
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

    EXPECT_EQ(fixture.pad->Endpoint(0x02).writes.size(), 15u);
    EXPECT_EQ(fixture.log.errors.size(), 15u);
    EXPECT_EQ(fixture.log.warnings.size(), 4u);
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

TEST(Controller, test_switch2pro_buttons)
{
    struct Bit
    {
        uint8_t offset;
        uint8_t mask;
        size_t pin;
    };
    const std::map<uint8_t, std::vector<Bit>> expected{
        {0x05, {{5, 0x01, 3}, {5, 0x02, 4}, {5, 0x04, 1}, {5, 0x08, 2}, {5, 0x40, 5}, {5, 0x80, 6}, {6, 0x01, 11}, {6, 0x02, 7}, {6, 0x04, 8}, {6, 0x08, 12}, {6, 0x10, 13}, {6, 0x20, 14}, {6, 0x40, 17}, {7, 0x01, 33}, {7, 0x02, 32}, {7, 0x04, 35}, {7, 0x08, 34}, {7, 0x40, 9}, {7, 0x80, 10}, {8, 0x01, 15}, {8, 0x02, 16}}},
        {0x09, {{3, 0x01, 1}, {3, 0x02, 2}, {3, 0x04, 3}, {3, 0x08, 4}, {3, 0x10, 5}, {3, 0x20, 6}, {3, 0x40, 7}, {3, 0x80, 8}, {4, 0x01, 33}, {4, 0x02, 35}, {4, 0x04, 34}, {4, 0x08, 32}, {4, 0x10, 9}, {4, 0x20, 10}, {4, 0x40, 11}, {4, 0x80, 12}, {5, 0x01, 13}, {5, 0x02, 14}, {5, 0x04, 15}, {5, 0x08, 16}, {5, 0x10, 17}}},
    };

    Fixture fixture;
    for (const auto &[id, bits] : expected)
    {
        EXPECT_TRUE(PressedPins(Parse(fixture, Report(id))).empty());

        const uint8_t first = bits.front().offset;
        const uint8_t last = bits.back().offset;
        for (uint8_t offset = first; offset <= last; offset++)
        {
            for (int bit = 0; bit < 8; bit++)
            {
                const uint8_t mask = 1 << bit;
                std::vector<size_t> pins;
                for (const Bit &entry : bits)
                {
                    if (entry.offset == offset && entry.mask == mask)
                        pins.push_back(entry.pin);
                }

                Bytes report = Report(id);
                report[offset] = mask;
                EXPECT_EQ(PressedPins(Parse(fixture, report)), pins) << "report " << int(id) << " byte " << int(offset) << " mask " << int(mask);
            }
        }
    }
}

TEST(Controller, test_switch2pro_sticks_follow_the_calibration)
{
    Fixture fixture;
    ASSERT_EQ(fixture.controller->Initialize(), Status::Success);

    // Left: center (1971,2102), above (1582,1510), below (1594,1520). Right: (2092,2112), (1489,1590), (1578,1570).
    const std::map<uint8_t, std::pair<size_t, size_t>> offsets{{0x05, {11, 14}}, {0x09, {6, 9}}};
    for (const auto &[id, sticks] : offsets)
    {
        const auto parse = [&](int leftX, int leftY, int rightX, int rightY)
        {
            Bytes report = Report(id);
            SetStick(report, sticks.first, leftX, leftY);
            SetStick(report, sticks.second, rightX, rightY);
            return Parse(fixture, report);
        };
        const auto expectAxes = [](const RawInputData &data, float x, float y, float z, float rz)
        {
            EXPECT_NEAR(data.analog[AnalogAxis::X], x, 0.001f);
            EXPECT_NEAR(data.analog[AnalogAxis::Y], y, 0.001f);
            EXPECT_NEAR(data.analog[AnalogAxis::Z], z, 0.001f);
            EXPECT_NEAR(data.analog[AnalogAxis::Rz], rz, 0.001f);
        };

        expectAxes(parse(1971, 2102, 2092, 2112), 0.0f, 0.0f, 0.0f, 0.0f);
        expectAxes(parse(1971 + 1582, 2102 + 1510, 2092 + 1489, 2112 + 1590), 1.0f, -1.0f, 1.0f, -1.0f);
        expectAxes(parse(1971 - 1594, 2102 - 1520, 2092 - 1578, 2112 - 1570), -1.0f, 1.0f, -1.0f, 1.0f);
        expectAxes(parse(1971 + 791, 2102 - 760, 2092 - 789, 2112 + 795), 0.5f, 0.5f, -0.5f, -0.5f);
        expectAxes(parse(4095, 0, 0, 4095), 1.0f, 1.0f, -1.0f, -1.0f);
    }
}

TEST(Controller, test_switch2pro_user_calibration_wins_over_the_factory_one)
{
    Fixture fixture;
    Bytes user{0xB2, 0xA1};
    user.insert(user.end(), RightCalibration.begin(), RightCalibration.end());
    fixture.pad->flash[0x1FC040] = user;
    ASSERT_EQ(fixture.controller->Initialize(), Status::Success);

    Bytes report = Report(0x05);
    SetStick(report, 11, 2092, 2112);
    SetStick(report, 14, 2092, 2112);
    const RawInputData data = Parse(fixture, report);
    EXPECT_FLOAT_EQ(data.analog[AnalogAxis::X], 0.0f);
    EXPECT_FLOAT_EQ(data.analog[AnalogAxis::Y], 0.0f);
    EXPECT_FLOAT_EQ(data.analog[AnalogAxis::Z], 0.0f);
}

TEST(Controller, test_switch2pro_unusable_calibration_falls_on_nominal_bounds)
{
    const Bytes blank(0x40, 0xFF);
    const Bytes zeroed(0x40, 0x00);
    for (const Bytes &flash : {blank, zeroed})
    {
        Fixture fixture;
        fixture.pad->flash[0x13080] = flash;
        fixture.pad->flash[0x130C0] = flash;
        ASSERT_EQ(fixture.controller->Initialize(), Status::Success);
        EXPECT_EQ(fixture.log.warnings.size(), 2u);

        Bytes report = Report(0x05);
        SetStick(report, 11, 2048, 2048);
        SetStick(report, 14, 3548, 548);
        const RawInputData data = Parse(fixture, report);
        EXPECT_FLOAT_EQ(data.analog[AnalogAxis::X], 0.0f);
        EXPECT_FLOAT_EQ(data.analog[AnalogAxis::Y], 0.0f);
        EXPECT_FLOAT_EQ(data.analog[AnalogAxis::Z], 1.0f);
        EXPECT_FLOAT_EQ(data.analog[AnalogAxis::Rz], 1.0f);
    }
}

TEST(Controller, test_switch2pro_motion_of_a_pad_held_upright)
{
    Fixture fixture;
    Bytes report{0x05};
    report.insert(report.end(), RestReport.begin(), RestReport.end());
    ASSERT_EQ(report.size(), PacketSize);

    // Raw (-556, 4050, 191): gravity pulls toward the bottom edge, so the reaction is on -Z.
    const RawInputData data = Parse(fixture, report);
    EXPECT_NEAR(data.motion.accel[0], -556 * 8 * StandardGravity / 32767, 0.001f);
    EXPECT_NEAR(data.motion.accel[1], 191 * 8 * StandardGravity / 32767, 0.001f);
    EXPECT_NEAR(data.motion.accel[2], -4050 * 8 * StandardGravity / 32767, 0.001f);

    // Raw (-15, 31, -18).
    EXPECT_NEAR(data.motion.gyro[0], -15 * 34.8f / 32767, 0.00001f);
    EXPECT_NEAR(data.motion.gyro[1], -18 * 34.8f / 32767, 0.00001f);
    EXPECT_NEAR(data.motion.gyro[2], -31 * 34.8f / 32767, 0.00001f);
}

TEST(Controller, test_switch2pro_gyro_bias)
{
    Fixture fixture;
    ASSERT_EQ(fixture.controller->Initialize(), Status::Success);
    const RawInputData data = Parse(fixture, Report(0x05));
    EXPECT_NEAR(data.motion.gyro[0], 0.014305f, 0.00001f);
    EXPECT_NEAR(data.motion.gyro[1], 0.0f, 0.0001f);
    EXPECT_NEAR(data.motion.gyro[2], -0.004969f, 0.00001f);

    for (const Bytes &unusable : {Bytes(16, 0xFF), Bytes{0, 0, 0, 0, 0, 0, 0x80, 0x3F, 0, 0, 0, 0, 0, 0, 0, 0}})
    {
        Fixture ignored;
        ignored.pad->flash[0x13040] = unusable;
        ASSERT_EQ(ignored.controller->Initialize(), Status::Success);
        EXPECT_EQ(ignored.log.warnings.size(), 1u);
        EXPECT_EQ(Parse(ignored, Report(0x05)).motion.gyro[0], 0.0f);
    }
}

TEST(Controller, test_switch2pro_rumble_packets)
{
    const Bytes neutral{0x87, 0x01, 0x20, 0x11, 0x00};
    const Bytes strongest{0x87, 0x15, 0x27, 0x51, 0x71};
    const RumbleActuator full{.amp_low = 1.0f, .amp_high = 1.0f};
    const RumbleActuator tooMuch{.amp_low = 9.0f, .amp_high = 9.0f};

    const auto packet = [](uint8_t id, size_t size, int frames, uint8_t counter, const Bytes &left, const Bytes &right)
    {
        Bytes bytes(size, 0x00);
        bytes[0] = id;
        bytes[0x01] = bytes[0x11] = 0x50 | counter;
        for (int i = 0; i < frames; i++)
        {
            std::copy(left.begin(), left.end(), bytes.begin() + 0x02 + i * 5);
            std::copy(right.begin(), right.end(), bytes.begin() + 0x12 + i * 5);
        }
        return bytes;
    };

    Fixture usb;
    ASSERT_EQ(usb.controller->Initialize(), Status::Success);
    EXPECT_TRUE(usb.controller->Support(SUPPORTS_RUMBLE));
    EXPECT_TRUE(usb.controller->Support(SUPPORTS_MOTION));
    ASSERT_EQ(usb.controller->SetRumble(0, RumbleValue{full, {}}), Status::Success);
    ASSERT_EQ(usb.controller->SetRumble(0, RumbleValue{{}, tooMuch}), Status::Success);
    ASSERT_EQ(usb.controller->SetRumble(0, RumbleValue{}), Status::Success);
    EXPECT_EQ(usb.pad->Endpoint(0x01).writes, (std::vector<Bytes>{
                                                  packet(0x02, 64, 1, 0, strongest, neutral),
                                                  packet(0x02, 64, 1, 1, neutral, strongest),
                                                  packet(0x02, 64, 1, 2, neutral, neutral),
                                              }));
    EXPECT_EQ(usb.controller->SetRumble(1, RumbleValue{}), Status::InvalidIndex);

    BluetoothFixture bluetooth;
    ASSERT_EQ(bluetooth.controller->Initialize(), Status::Success);
    ASSERT_EQ(bluetooth.controller->SetRumble(0, RumbleValue{full, {}}), Status::Success);
    EXPECT_EQ(bluetooth.pad->Endpoint(0x01).writes, std::vector<Bytes>{packet(0x00, 33, 3, 0, strongest, neutral)});
}

TEST(Controller, test_switch2pro_rumble_never_exceeds_the_cap)
{
    Fixture fixture;
    ASSERT_EQ(fixture.controller->Initialize(), Status::Success);

    for (float frequency : {0.0f, 1.0f, 40.0f, 160.0f, 320.0f, 1252.0f, 1000000.0f})
    {
        for (float amplitude : {0.0f, 0.3f, 1.0f, 50.0f})
        {
            const RumbleActuator actuator{amplitude, frequency, amplitude, frequency};
            ASSERT_EQ(fixture.controller->SetRumble(0, RumbleValue{actuator, actuator}), Status::Success);

            const Bytes &packet = fixture.pad->Endpoint(0x01).writes.back();
            for (size_t side : {0x02, 0x12})
            {
                uint64_t frame = 0;
                for (int i = 0; i < 5; i++)
                    frame |= uint64_t(packet[side + i]) << (8 * i);
                const uint32_t expected = std::min(amplitude, 1.0f) * 453;
                EXPECT_EQ((frame >> 10) & 0x3FF, expected);
                EXPECT_EQ((frame >> 30) & 0x3FF, expected);
                EXPECT_EQ(frame & 0x3FF, (frame >> 20) & 0x3FF);
            }
        }
    }
}

TEST(Controller, test_switch2pro_repeats_the_rumble_until_it_stops)
{
    Fixture fixture;
    ASSERT_EQ(fixture.controller->Initialize(), Status::Success);
    const std::vector<Bytes> &writes = fixture.pad->Endpoint(0x01).writes;

    const auto poll = [&]
    {
        fixture.pad->Endpoint(0x81).reads.push_back(Report(0x05));
        NormalizedButtonData data;
        uint16_t inputIdx = 0;
        EXPECT_EQ(fixture.controller->ReadInput(&data, &inputIdx, 0), Status::Success);
    };

    poll();
    EXPECT_TRUE(writes.empty());

    const RumbleValue rumble{{.amp_low = 0.5f}, {}};
    ASSERT_EQ(fixture.controller->SetRumble(0, rumble), Status::Success);
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    poll();
    ASSERT_EQ(writes.size(), 2u);
    EXPECT_EQ(Bytes(writes[0].begin() + 2, writes[0].begin() + 7), Bytes(writes[1].begin() + 2, writes[1].begin() + 7));

    ASSERT_EQ(fixture.controller->SetRumble(0, RumbleValue{}), Status::Success);
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    poll();
    EXPECT_EQ(writes.size(), 3u);

    ASSERT_EQ(fixture.controller->SetRumble(0, rumble), Status::Success);
    fixture.pad->Endpoint(0x01).failWrites = true;
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    poll();
    poll();
    EXPECT_EQ(fixture.log.warnings.size(), 1u);
}

TEST(Controller, test_switch2pro_pairing_advertisement)
{
    const auto isPairing = [](const Bytes &bytes) { return Switch2ProController::IsPairingAdvertisement(bytes); };

    Bytes advertisement{0x02, 0x01, 0x06, 0x00, 0x00, 0x1b, 0xff, 0x53, 0x05, 0x01, 0x00, 0x03, 0x7e, 0x05, 0x69, 0x20, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0f};
    EXPECT_TRUE(isPairing(advertisement));

    for (size_t i = 19; i < 25; i++)
    {
        Bytes reconnecting = advertisement;
        reconnecting[i] = 0x01;
        EXPECT_FALSE(isPairing(reconnecting));
    }

    Bytes otherProduct = advertisement;
    otherProduct[14] = 0x66;
    EXPECT_FALSE(isPairing(otherProduct));

    EXPECT_FALSE(isPairing(Bytes(advertisement.begin(), advertisement.begin() + 24)));
    EXPECT_FALSE(isPairing({}));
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

    for (AnalogAxis axis : {AnalogAxis::X, AnalogAxis::Y, AnalogAxis::Z, AnalogAxis::Rz})
        EXPECT_EQ(config.analogDeadzonePercent[axis], 10);

    ::syscon::config::GlobalConfig global;
    ::syscon::config::LoadGlobalConfig(CONFIG_FULLPATH_PROJECT, &global);
    EXPECT_TRUE(global.switch2pro_bluetooth);
}
