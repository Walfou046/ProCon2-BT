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

    /*
        The console has one queue of events for every connection: this hands each event to its link.

        A thread of its own runs Dispatch() and does nothing else. The threads that play the pads
        wait for hid, and hid can wait for the Bluetooth driver: the queue must not wait for them.
    */
    class Switch2ProBluetoothEvents
    {
    public:
        // bleEvent is the one from btRegisterBleEvent.
        explicit Switch2ProBluetoothEvents(Event *bleEvent);

        void Dispatch(u64 timeout_ns);

    private:
        friend class Switch2ProBluetoothLink;

        Event *const m_bleEvent;
        // Guards the links, their messages and their groups.
        std::mutex m_mutex;
        std::vector<Switch2ProBluetoothLink *> m_links;
        BtdrvLeEventInfo m_event{};
        Result m_lastResult = 0;
    };

    // The links one thread reads: a pad, or both halves of a pair.
    struct Switch2ProBluetoothGroup
    {
        Switch2ProBluetoothGroup() { ueventCreate(&arrival, true); }

        UEvent arrival;
        std::vector<Switch2ProBluetoothLink *> links;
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

        // From here on these links are read together.
        static void Group(const std::vector<std::shared_ptr<Switch2ProBluetoothLink>> &links);

        // Once for each connection, and Close() does not undo it: a pad keeps its link when its controller is replaced.
        bool SubscribeReplies();
        bool SubscribeReports();

        void Open();
        void Close();

        controllerlib::Status WriteCommand(const u8 *data, size_t size);
        controllerlib::Status WriteRumble(const u8 *data, size_t size);

        // Only one thread at a time may read the links of a group.
        controllerlib::Status ReadReply(u8 *buffer, size_t *size, u64 timeout_us);
        // A report on another link of the group ends the wait too, so that neither half of a pair waits for the other.
        controllerlib::Status ReadReport(u8 *buffer, size_t *size, u64 timeout_us);

        Model GetModel() const { return m_model; }
        u32 GetReportCount() const { return m_reportCount; }
        // How much later than the quickest one the last report arrived, by the pad's own clock.
        s32 GetReportDelayMs() const { return m_reportDelayMs; }
        // For how long a report has been waiting to be read.
        u64 GetUnreadMs() const;
        // Whether the C button was held since the last call.
        bool TakeCPressed() { return m_cPressed.exchange(false); }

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
        bool WaitForArrival(u64 deadline_tick) const;
        void OnEvent(const BtdrvLeEventInfo &event);
        void OnReport(const u8 *data, size_t size);

        const Model m_model;
        const u32 m_connection;
        Switch2ProBluetoothEvents &m_events;
        const BtdrvGattId m_service;
        const bool m_isPrimary;

        std::shared_ptr<Switch2ProBluetoothGroup> m_group = std::make_shared<Switch2ProBluetoothGroup>();
        std::atomic<bool> m_open{false};
        std::atomic<bool> m_subscribedToReplies{false};
        bool m_subscribedToReports = false;
        std::atomic<u32> m_reportCount{0};
        std::atomic<s32> m_reportDelayMs{0};
        s64 m_smallestClockOffsetMs = 0;
        u64 m_unreadSince = 0;
        std::atomic<bool> m_cPressed{false};
        Result m_lastWriteResult = 0;
        u32 m_lastEventStatus = 0;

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
