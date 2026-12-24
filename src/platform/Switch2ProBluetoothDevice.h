#pragma once
#include <switch.h>
#include "IUSBDevice.h"
#include "drivers/Switch2ProController.h"
#include <atomic>
#include <memory>
#include <mutex>
#include <vector>

/*
    A Switch 2 Pro Controller or a pair of Joy-Con 2 reached over Bluetooth LE, dressed up as the
    USB device Switch2ProController knows: the same two interfaces for each pad, whose endpoints
    are GATT characteristics here.

    UUIDs and packet layouts come from https://github.com/ndeadly/switch2_controller_research.
    The order of the calls is the one a console on firmware 23.0.1 accepted.
*/
namespace syscon
{
    class Switch2ProBluetoothLink;

    // The console has one queue of events for every connection: this hands each event to its link.
    class Switch2ProBluetoothEvents
    {
    public:
        // bleEvent is the one from btRegisterBleEvent.
        explicit Switch2ProBluetoothEvents(Event *bleEvent);

        // Only one thread at a time may call these.
        void Wait(u64 timeout_us);
        bool HasReport();

    private:
        friend class Switch2ProBluetoothLink;

        Event *const m_bleEvent;
        // On the way to sleep, a link may be destroyed by the thread that releases the controllers.
        std::mutex m_linksMutex;
        std::vector<Switch2ProBluetoothLink *> m_links;
        BtdrvLeEventInfo m_event{};
    };

    class Switch2ProBluetoothLink
    {
    public:
        using Model = controllerlib::Switch2ProController::Model;

        static const BtdrvGattAttributeUuid ServiceUuid;

        // Largest reply plus the ATT header.
        static constexpr u16 MinimumMtu = controllerlib::Switch2ProController::MaxReplySize + 3;

        // Requires the service's GATT data path.
        Switch2ProBluetoothLink(Model model, u32 connection, Switch2ProBluetoothEvents &events, const BtmGattService &service);
        ~Switch2ProBluetoothLink();

        Switch2ProBluetoothLink(const Switch2ProBluetoothLink &) = delete;
        Switch2ProBluetoothLink &operator=(const Switch2ProBluetoothLink &) = delete;

        // Once for each connection, and Close() does not undo it: a pad keeps its link when its controller is replaced.
        bool SubscribeReplies();
        bool SubscribeReports();

        void Open();
        void Close() { m_open = false; }

        controllerlib::Status WriteCommand(const u8 *data, size_t size);
        controllerlib::Status WriteRumble(const u8 *data, size_t size);

        // See Switch2ProBluetoothEvents::Wait about threads.
        controllerlib::Status ReadReply(u8 *buffer, size_t *size, u64 timeout_us);
        // A report on another link ends the wait too, so that neither half of a pair waits for the other.
        controllerlib::Status ReadReport(u8 *buffer, size_t *size, u64 timeout_us);

        Model GetModel() const { return m_model; }
        u32 GetReportCount() const { return m_reportCount; }
        // How much later than the quickest one the last report arrived, by the pad's own clock.
        s32 GetReportDelayMs() const { return m_reportDelayMs; }

    private:
        friend class Switch2ProBluetoothEvents;

        struct Message
        {
            u8 data[controllerlib::Switch2ProController::MaxReplySize];
            size_t size = 0;
        };

        bool Subscribe(const char *name, const BtdrvGattId &characteristic);
        controllerlib::Status Write(const BtdrvGattId &characteristic, const u8 *data, size_t size);
        controllerlib::Status Read(Message &message, u8 *buffer, size_t *size, u64 timeout_us);
        void OnEvent(const BtdrvLeEventInfo &event);
        void OnReport(const u8 *data, size_t size);

        const Model m_model;
        const u32 m_connection;
        Switch2ProBluetoothEvents &m_events;
        const BtdrvGattId m_service;
        const bool m_isPrimary;

        std::atomic<bool> m_open{false};
        bool m_subscribedToReplies = false;
        bool m_subscribedToReports = false;
        std::atomic<u32> m_reportCount{0};
        std::atomic<s32> m_reportDelayMs{0};
        s64 m_smallestClockOffsetMs = 0;
        Result m_lastWriteResult = 0;

        Message m_reply;
        Message m_report;
    };

    class Switch2ProBluetoothDevice : public controllerlib::IUSBDevice
    {
    public:
        explicit Switch2ProBluetoothDevice(std::vector<std::shared_ptr<Switch2ProBluetoothLink>> links);
        ~Switch2ProBluetoothDevice() override;

        controllerlib::Status Open() override;
        void Close() override;

    private:
        std::vector<std::shared_ptr<Switch2ProBluetoothLink>> m_links;
    };
} // namespace syscon
