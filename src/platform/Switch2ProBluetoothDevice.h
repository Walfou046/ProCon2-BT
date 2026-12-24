#pragma once
#include <switch.h>
#include "IUSBDevice.h"
#include "drivers/Switch2ProController.h"
#include <atomic>
#include <memory>

/*
    A Switch 2 Pro Controller reached over Bluetooth LE, dressed up as the USB device
    Switch2ProController knows: the same two interfaces, whose endpoints are GATT
    characteristics here.

    UUIDs and packet layouts come from https://github.com/ndeadly/switch2_controller_research.
    The order of the calls is the one a console on firmware 23.0.1 accepted.
*/
namespace syscon
{
    class Switch2ProBluetoothLink
    {
    public:
        static const BtdrvGattAttributeUuid ServiceUuid;

        // Largest reply plus the ATT header.
        static constexpr u16 MinimumMtu = controllerlib::Switch2ProController::MaxReplySize + 3;

        // Requires the service's GATT data path. bleEvent is the one from btRegisterBleEvent.
        Switch2ProBluetoothLink(u32 connection, Event *bleEvent, const BtmGattService &service);

        bool SubscribeReplies();
        bool SubscribeReports();

        controllerlib::Status WriteCommand(const u8 *data, size_t size);
        controllerlib::Status WriteRumble(const u8 *data, size_t size);

        // Both take events off the shared queue, so only one thread at a time may call them.
        controllerlib::Status ReadReply(u8 *buffer, size_t *size, u64 timeout_us);
        controllerlib::Status ReadReport(u8 *buffer, size_t *size, u64 timeout_us);

        void Close() { m_open = false; }

        u32 GetReportCount() const { return m_reportCount; }
        // How much later than the quickest one the last report arrived, by the pad's own clock.
        s32 GetReportDelayMs() const { return m_reportDelayMs; }

    private:
        struct Message
        {
            u8 data[controllerlib::Switch2ProController::MaxReplySize];
            size_t size = 0;
        };

        bool Subscribe(const char *name, const BtdrvGattId &characteristic);
        controllerlib::Status Write(const BtdrvGattId &characteristic, const u8 *data, size_t size);
        controllerlib::Status Read(Message &message, u8 *buffer, size_t *size, u64 timeout_us);
        void WaitEvent(u64 timeout_us);
        void OnReport(const u8 *data, size_t size);

        const u32 m_connection;
        Event *const m_bleEvent;
        const BtdrvGattId m_service;
        const bool m_isPrimary;

        std::atomic<bool> m_open{true};
        std::atomic<bool> m_subscribed{false};
        std::atomic<u32> m_reportCount{0};
        std::atomic<s32> m_reportDelayMs{0};
        s64 m_smallestClockOffsetMs = 0;
        Result m_lastWriteResult = 0;

        Message m_reply;
        Message m_report;
        BtdrvLeEventInfo m_event{};
    };

    class Switch2ProBluetoothDevice : public controllerlib::IUSBDevice
    {
    public:
        explicit Switch2ProBluetoothDevice(std::shared_ptr<Switch2ProBluetoothLink> link);
        ~Switch2ProBluetoothDevice() override;

        controllerlib::Status Open() override;
        void Close() override;

    private:
        std::shared_ptr<Switch2ProBluetoothLink> m_link;
    };
} // namespace syscon
