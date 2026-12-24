#include "Switch2ProBluetoothDevice.h"
#include "SwitchLogger.h"

#include <algorithm>
#include <cstring>

using namespace controllerlib;

namespace syscon
{
    namespace
    {
        // GATT carries UUIDs least significant byte first.
        consteval BtdrvGattAttributeUuid MakeUuid(u64 high, u64 low)
        {
            BtdrvGattAttributeUuid uuid{.size = 16, .uuid = {}};
            for (int i = 0; i < 8; i++)
            {
                uuid.uuid[i] = static_cast<u8>(low >> (8 * i));
                uuid.uuid[8 + i] = static_cast<u8>(high >> (8 * i));
            }
            return uuid;
        }

        consteval BtdrvGattId MakeCharacteristic(u64 high, u64 low)
        {
            return {.instance_id = 0, .pad = {}, .uuid = MakeUuid(high, low)};
        }

        constexpr BtdrvGattId ReportCharacteristic = MakeCharacteristic(0xab7de9be89fe49ad, 0x828f118f09df7fd2);
        constexpr BtdrvGattId ProRumbleCharacteristic = MakeCharacteristic(0xcc483f519258427d, 0xa939630c31f72b05);
        constexpr BtdrvGattId JoyConLeftRumbleCharacteristic = MakeCharacteristic(0x289326cba471485d, 0xa8f4240c14f18241);
        constexpr BtdrvGattId JoyConRightRumbleCharacteristic = MakeCharacteristic(0xfa19b0fbcd1f46a7, 0x84a1bbb09e00c149);
        constexpr BtdrvGattId CommandCharacteristic = MakeCharacteristic(0x649d4ac98eb74e6c, 0xaf441ea54fe5f005);
        constexpr BtdrvGattId ReplyCharacteristic = MakeCharacteristic(0xc765a961d9d84d36, 0xa20a5315b111836a);

        constexpr BtdrvGattId NotificationDescriptor{.instance_id = 0, .pad = {}, .uuid = {.size = 2, .uuid = {0x02, 0x29}}};
        constexpr u8 EnableNotifications[] = {0x01, 0x00};

        // Undocumented: the only event type seen for writes, subscriptions and notifications alike.
        constexpr u32 GattOperationEvent = 8;
        constexpr u8 NotificationFlag = BIT(2);

        constexpr u64 SubscribeTimeoutUs = 2000 * 1000;

        const BtdrvGattId &GetRumbleCharacteristic(Switch2ProController::Model model)
        {
            switch (model)
            {
                case Switch2ProController::Model::JoyConLeft:
                    return JoyConLeftRumbleCharacteristic;
                case Switch2ProController::Model::JoyConRight:
                    return JoyConRightRumbleCharacteristic;
                case Switch2ProController::Model::Pro:
                    break;
            }
            return ProRumbleCharacteristic;
        }

        bool operator==(const BtdrvGattAttributeUuid &a, const BtdrvGattAttributeUuid &b)
        {
            return a.size == b.size && std::memcmp(a.uuid, b.uuid, a.size) == 0;
        }

        class BluetoothEndpoint : public IUSBEndpoint
        {
        public:
            BluetoothEndpoint(std::shared_ptr<Switch2ProBluetoothLink> link, u8 address)
                : m_link(std::move(link))
            {
                m_descriptor.bLength = sizeof(EndpointDescriptor);
                m_descriptor.bDescriptorType = 0x05; // USB_DT_ENDPOINT
                m_descriptor.bEndpointAddress = address;
                m_descriptor.bmAttributes = 0x03; // interrupt
                m_descriptor.wMaxPacketSize = Switch2ProController::ReportSize;
                m_descriptor.bInterval = 1;
            }

            Status Open(int maxPacketSize) override
            {
                (void)maxPacketSize;
                return Status::Success;
            }

            void Close() override {}

            Status Write(const uint8_t *inBuffer, size_t bufferSize) override
            {
                switch (m_descriptor.bEndpointAddress)
                {
                    case Switch2ProController::CommandOutAddress:
                        return m_link->WriteCommand(inBuffer, bufferSize);
                    case Switch2ProController::ReportOutAddress:
                        return m_link->WriteRumble(inBuffer, bufferSize);
                    default:
                        return Status::InvalidEndpoint;
                }
            }

            Status Read(uint8_t *outBuffer, size_t *bufferSizeInOut, uint64_t aTimeoutUs) override
            {
                switch (m_descriptor.bEndpointAddress)
                {
                    case Switch2ProController::CommandInAddress:
                        return m_link->ReadReply(outBuffer, bufferSizeInOut, aTimeoutUs);
                    case Switch2ProController::ReportInAddress:
                        return m_link->ReadReport(outBuffer, bufferSizeInOut, aTimeoutUs);
                    default:
                        return Status::InvalidEndpoint;
                }
            }

            Direction GetDirection() override { return static_cast<Direction>(m_descriptor.bEndpointAddress & USB_ENDPOINT_IN); }
            EndpointDescriptor *GetDescriptor() override { return &m_descriptor; }

        private:
            std::shared_ptr<Switch2ProBluetoothLink> m_link;
            EndpointDescriptor m_descriptor{};
        };

        class BluetoothInterface : public IUSBInterface
        {
        public:
            BluetoothInterface(const std::shared_ptr<Switch2ProBluetoothLink> &link, u8 number, u8 inAddress, u8 outAddress)
                : m_in(link, inAddress),
                  m_out(link, outAddress)
            {
                m_descriptor.bLength = sizeof(InterfaceDescriptor);
                m_descriptor.bDescriptorType = 0x04; // USB_DT_INTERFACE
                m_descriptor.bInterfaceNumber = number;
                m_descriptor.bNumEndpoints = 2;
                m_descriptor.bInterfaceClass = 0xFF; // vendor specific
            }

            Status Open() override { return Status::Success; }
            void Close() override {}

            Status ControlTransferInput(uint8_t, uint8_t, uint16_t, uint16_t, void *, uint16_t *) override { return Status::NotImplemented; }
            Status ControlTransferOutput(uint8_t, uint8_t, uint16_t, uint16_t, const void *, uint16_t) override { return Status::NotImplemented; }

            IUSBEndpoint *GetEndpoint(IUSBEndpoint::Direction direction, uint8_t index) override
            {
                if (index != 0)
                    return nullptr;
                return direction == IUSBEndpoint::USB_ENDPOINT_IN ? &m_in : &m_out;
            }

            InterfaceDescriptor *GetDescriptor() override { return &m_descriptor; }

        private:
            BluetoothEndpoint m_in;
            BluetoothEndpoint m_out;
            InterfaceDescriptor m_descriptor{};
        };
    } // namespace

    constinit const BtdrvGattAttributeUuid Switch2ProBluetoothLink::ServiceUuid = MakeUuid(0xab7de9be89fe49ad, 0x828f118f09df7fd0);

    Switch2ProBluetoothEvents::Switch2ProBluetoothEvents(Event *bleEvent)
        : m_bleEvent(bleEvent)
    {
    }

    bool Switch2ProBluetoothEvents::HasReport()
    {
        std::lock_guard lock(m_linksMutex);
        return std::any_of(m_links.begin(), m_links.end(), [](const Switch2ProBluetoothLink *link) { return link->m_report.size != 0; });
    }

    /*
        btGetLeEventInfo hands over the pending event and lets the next one in, so it is called
        exactly once per signal. Everything that is queued is taken at once: a pair sends about 500
        reports a second, and taking one per input would let the console act on old ones.
    */
    void Switch2ProBluetoothEvents::Wait(u64 timeout_us)
    {
        while (R_SUCCEEDED(eventWait(m_bleEvent, timeout_us * 1000)))
        {
            timeout_us = 0;

            BtdrvBleEventType type{};
            const Result rc = btGetLeEventInfo(&m_event, sizeof(m_event), &type);
            if (R_FAILED(rc))
            {
                syscon::logger::LogError("Switch2ProBluetooth: reading an event failed (0x%08X)", rc);
                return;
            }

            if (static_cast<u32>(type) != GattOperationEvent)
                continue;

            std::lock_guard lock(m_linksMutex);
            for (Switch2ProBluetoothLink *link : m_links)
            {
                if (m_event.unk_x4 == link->m_connection)
                    link->OnEvent(m_event);
            }
        }
    }

    Switch2ProBluetoothLink::Switch2ProBluetoothLink(Model model, u32 connection, Switch2ProBluetoothEvents &events, const BtmGattService &service)
        : m_model(model),
          m_connection(connection),
          m_events(events),
          m_service{.instance_id = static_cast<u8>(service.instance_id), .pad = {}, .uuid = service.uuid},
          m_isPrimary(service.primary_service != 0)
    {
        std::lock_guard lock(m_events.m_linksMutex);
        m_events.m_links.push_back(this);
    }

    Switch2ProBluetoothLink::~Switch2ProBluetoothLink()
    {
        std::lock_guard lock(m_events.m_linksMutex);
        std::erase(m_events.m_links, this);
    }

    void Switch2ProBluetoothLink::Open()
    {
        m_reply.size = 0;
        m_report.size = 0;
        m_open = true;
    }

    bool Switch2ProBluetoothLink::SubscribeReplies()
    {
        if (m_subscribedToReplies)
            return true;

        if (!Subscribe("replies", ReplyCharacteristic))
            return false;

        const u64 deadline = armGetSystemTick() + armNsToTicks(SubscribeTimeoutUs * 1000);
        while (!m_subscribedToReplies && armGetSystemTick() < deadline)
            m_events.Wait(20 * 1000);

        if (!m_subscribedToReplies)
            syscon::logger::LogError("Switch2ProBluetooth: the pad did not confirm the subscription to its replies");
        return m_subscribedToReplies;
    }

    bool Switch2ProBluetoothLink::SubscribeReports()
    {
        if (!m_subscribedToReports)
            m_subscribedToReports = Subscribe("reports", ReportCharacteristic);
        return m_subscribedToReports;
    }

    bool Switch2ProBluetoothLink::Subscribe(const char *name, const BtdrvGattId &characteristic)
    {
        Result rc = btLeClientRegisterNotification(m_connection, m_isPrimary, &m_service, &characteristic);
        if (R_SUCCEEDED(rc))
            rc = btLeClientWriteDescriptor(m_connection, m_isPrimary, &m_service, &characteristic, &NotificationDescriptor, EnableNotifications, sizeof(EnableNotifications), 0);

        if (R_FAILED(rc))
            syscon::logger::LogError("Switch2ProBluetooth: subscribing to the %s failed (0x%08X)", name, rc);
        return R_SUCCEEDED(rc);
    }

    Status Switch2ProBluetoothLink::WriteCommand(const u8 *data, size_t size)
    {
        m_reply.size = 0;
        return Write(CommandCharacteristic, data, size);
    }

    Status Switch2ProBluetoothLink::WriteRumble(const u8 *data, size_t size)
    {
        return Write(GetRumbleCharacteristic(m_model), data, size);
    }

    Status Switch2ProBluetoothLink::Write(const BtdrvGattId &characteristic, const u8 *data, size_t size)
    {
        if (!m_open)
            return Status::WriteFailed;

        const Result rc = btLeClientWriteCharacteristic(m_connection, m_isPrimary, &m_service, &characteristic, data, size, 0, false);
        if (rc != m_lastWriteResult && R_FAILED(rc))
            syscon::logger::LogError("Switch2ProBluetooth: write failed (0x%08X)", rc);
        m_lastWriteResult = rc;

        return R_SUCCEEDED(rc) ? Status::Success : Status::WriteFailed;
    }

    Status Switch2ProBluetoothLink::ReadReply(u8 *buffer, size_t *size, u64 timeout_us)
    {
        return Read(m_reply, buffer, size, timeout_us);
    }

    Status Switch2ProBluetoothLink::ReadReport(u8 *buffer, size_t *size, u64 timeout_us)
    {
        return Read(m_report, buffer, size, timeout_us);
    }

    Status Switch2ProBluetoothLink::Read(Message &message, u8 *buffer, size_t *size, u64 timeout_us)
    {
        const u64 deadline = armGetSystemTick() + armNsToTicks(timeout_us * 1000);

        while (message.size == 0)
        {
            if (!m_open)
                return Status::ReadFailed;

            const u64 now = armGetSystemTick();
            const u64 remaining_us = now < deadline ? armTicksToNs(deadline - now) / 1000 : 0;
            m_events.Wait(remaining_us);

            if (message.size == 0 && (remaining_us == 0 || (&message == &m_report && m_events.HasReport())))
                return Status::Timeout;
        }

        *size = std::min(*size, message.size);
        std::memcpy(buffer, message.data, *size);
        message.size = 0;
        return Status::Success;
    }

    void Switch2ProBluetoothLink::OnEvent(const BtdrvLeEventInfo &event)
    {
        const u32 status = event.unk_x0;
        const BtdrvGattAttributeUuid &characteristic = event.uuid1;

        if (!(event.unk_x8 & NotificationFlag))
        {
            if (status != 0)
                syscon::logger::LogError("Switch2ProBluetooth: the pad %04x refused an operation (status %u, flags 0x%02X)", static_cast<unsigned>(m_model), status, event.unk_x8);
            else if (characteristic == ReplyCharacteristic.uuid)
                m_subscribedToReplies = true;
            return;
        }

        const size_t size = std::min<size_t>(event.size, sizeof(event.data));
        if (characteristic == ReportCharacteristic.uuid)
        {
            OnReport(event.data, size);
        }
        else if (characteristic == ReplyCharacteristic.uuid)
        {
            m_reply.size = std::min(size, sizeof(m_reply.data));
            std::memcpy(m_reply.data, event.data, m_reply.size);
        }
    }

    // The characteristic stands for the report id, which is not sent.
    void Switch2ProBluetoothLink::OnReport(const u8 *data, size_t size)
    {
        const size_t copied = std::min(size, sizeof(m_report.data) - 1);
        m_report.data[0] = Switch2ProController::ReportIdCommon;
        std::memcpy(m_report.data + 1, data, copied);
        m_report.size = copied + 1;

        u32 pad_clock_ms = 0;
        std::memcpy(&pad_clock_ms, data, std::min(size, sizeof(pad_clock_ms)));
        const s64 offset_ms = static_cast<s64>(armTicksToNs(armGetSystemTick()) / 1000000) - pad_clock_ms;

        if (m_reportCount == 0 || offset_ms < m_smallestClockOffsetMs)
            m_smallestClockOffsetMs = offset_ms;
        m_reportDelayMs = static_cast<s32>(offset_ms - m_smallestClockOffsetMs);
        m_reportCount++;
    }

    // Known by the product id of its first pad.
    Switch2ProBluetoothDevice::Switch2ProBluetoothDevice(std::vector<std::shared_ptr<Switch2ProBluetoothLink>> links)
        : m_links(std::move(links))
    {
        m_vendorID = Switch2ProController::VendorId;
        m_productID = static_cast<u16>(m_links.front()->GetModel());
        for (const auto &link : m_links)
        {
            m_interfaces.push_back(std::make_unique<BluetoothInterface>(link, Switch2ProController::HidInterfaceNumber, Switch2ProController::ReportInAddress, Switch2ProController::ReportOutAddress));
            m_interfaces.push_back(std::make_unique<BluetoothInterface>(link, Switch2ProController::CommandInterfaceNumber, Switch2ProController::CommandInAddress, Switch2ProController::CommandOutAddress));
        }
    }

    Switch2ProBluetoothDevice::~Switch2ProBluetoothDevice()
    {
        Close();
    }

    Status Switch2ProBluetoothDevice::Open()
    {
        for (const auto &link : m_links)
            link->Open();
        return Status::Success;
    }

    void Switch2ProBluetoothDevice::Close()
    {
        for (const auto &link : m_links)
            link->Close();
    }
} // namespace syscon
