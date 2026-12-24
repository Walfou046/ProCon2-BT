#include "bluetooth_module.h"

#include <switch.h>
#include "logger.h"
#include "controller_handler.h"
#include "Switch2ProBluetoothDevice.h"
#include "drivers/Switch2ProController.h"

#include <algorithm>
#include <atomic>
#include <cstring>

using namespace controllerlib;

namespace syscon::bluetooth
{
    namespace
    {
        constexpr u64 PollIntervalMs = 100;

        // Scanning shares the radio with the Joy-Cons, so it only runs part of the time.
        constexpr u64 ScanMs = 3000;
        constexpr u64 ScanPauseMs = 5000;

        constexpr u64 ConnectTimeoutMs = 15000;
        constexpr u64 ConnectSettleMs = 1000;
        constexpr u64 DiscoveryTimeoutMs = 15000;
        constexpr u64 DiscoverySettleMs = 500;
        constexpr u64 MtuTimeoutMs = 5000;
        constexpr u16 WantedMtu = 0x200;

        // The pad sends one report per connection interval, even at rest.
        constexpr u64 SilenceTimeoutMs = 3000;
        constexpr u64 StatisticsPeriodMs = 60000;

        /*
            The console may give the pad an interval of 45 ms, which is felt as input lag. 15 ms is the
            interval of the Joy-Cons, and one it already uses with this pad for a foreground application.
        */
        constexpr BtdrvBleConnectionParameter FastLink{
            .min_conn_interval = 12, // 1.25 ms units
            .max_conn_interval = 12,
            .min_ce_length = 0,
            .max_ce_length = 0,
            .slave_latency = 0,
            .supervision_tout = SilenceTimeoutMs / 10, // 10 ms units
        };
        constexpr u64 SlowReportMs = 20;
        constexpr u64 SpeedCheckMs = 5000;
        constexpr int MaxSpeedRequests = 5;

        // btm matches an advertisement against the company id, 0x01, these bytes, then 0x00.
        constexpr BtdrvBleAdvertisePacketParameter ScanFilter{.company_id = 0x0553, .pattern_data = {0x00, 0x03, 0x7E, 0x05, 0x69, 0x20}};

        alignas(0x1000) u8 g_thread_stack[0x4000];
        Thread g_thread{};
        std::atomic<bool> g_running{false};
        std::atomic<bool> g_awake{true};
        Event g_ble_event{};
        Service g_btdrv{};

        u64 NowMs()
        {
            return armTicksToNs(armGetSystemTick()) / 1000000;
        }

        // The loop retries for as long as the console is on: the same failure is logged once.
        bool Check(const char *step, Result rc)
        {
            static const char *failed_step = nullptr;
            static Result failed_rc = 0;

            if (R_SUCCEEDED(rc))
            {
                if (step == failed_step)
                    failed_step = nullptr;
                return true;
            }

            if (step != failed_step || rc != failed_rc)
                syscon::logger::LogError("Bluetooth: %s failed (0x%08X, 2%03d-%04d)", step, rc, R_MODULE(rc), R_DESCRIPTION(rc));
            failed_step = step;
            failed_rc = rc;
            return false;
        }

        // Gives up early when the console goes to sleep or sys-con exits.
        template <typename Condition>
        bool WaitUntil(u64 timeout_ms, Condition &&condition)
        {
            const u64 deadline = NowMs() + timeout_ms;
            while (g_running && g_awake)
            {
                if (condition())
                    return true;
                if (NowMs() >= deadline)
                    return false;
                svcSleepThread(PollIntervalMs * 1000000);
            }
            return false;
        }

        void Pause(u64 duration_ms)
        {
            WaitUntil(duration_ms, [] { return false; });
        }

        bool OpenServices()
        {
            // The Atmosphere runtime brings up libstratosphere's sm, not libnx's.
            if (!Check("opening sm", smInitialize()))
                return false;

            // Not btdrvInitialize: it also sends InitializeBluetoothDriver, to a driver the console already runs.
            const bool opened = Check("opening btm", btmInitialize()) && Check("opening bt", btInitialize()) && Check("opening btdrv", smGetService(&g_btdrv, "btdrv"));
            smExit();
            return opened && Check("registering the event", btRegisterBleEvent(&g_ble_event));
        }

        void CloseServices()
        {
            eventClose(&g_ble_event);
            serviceClose(&g_btdrv);
            btExit();
            btmExit();
        }

        bool Scan(BtdrvAddress *address)
        {
            static bool hint_logged = false;

            if (!Check("starting the scan", btmStartBleScanForGeneral(ScanFilter)))
                return false;

            const bool found = WaitUntil(ScanMs, [&]
                                         {
                BtdrvBleScanResult results[10];
                u8 count = 0;
                if (!Check("reading the scan results", btmGetBleScanResultsForGeneral(results, std::size(results), &count)))
                    return false;

                for (u8 i = 0; i < std::min<u8>(count, std::size(results)); i++)
                {
                    if (Switch2ProController::IsPairingAdvertisement(results[i].unk_x7))
                    {
                        *address = results[i].addr;
                        return true;
                    }

                    if (!hint_logged)
                        syscon::logger::LogInfo("Bluetooth: Switch 2 Pro Controller seen looking for the console it is paired with, hold its SYNC button to use it here");
                    hint_logged = true;
                }
                return false; });

            Check("stopping the scan", btmStopBleScanForGeneral());
            return found;
        }

        template <typename Match>
        bool FindConnection(u32 *connection, Match &&match)
        {
            BtdrvBleConnectionInfo connections[4];
            u8 count = 0;
            if (!Check("listing the connections", btmBleGetConnectionState(connections, std::size(connections), &count)))
                return false;

            for (u8 i = 0; i < std::min<u8>(count, std::size(connections)); i++)
            {
                if (connections[i].connection_handle != 0xFFFFFFFF && match(connections[i]))
                {
                    *connection = connections[i].connection_handle;
                    return true;
                }
            }
            return false;
        }

        bool IsConnected(u32 connection)
        {
            u32 found;
            return FindConnection(&found, [connection](const BtdrvBleConnectionInfo &info) { return info.connection_handle == connection; });
        }

        bool Connect(const BtdrvAddress &address, u32 *connection)
        {
            if (!Check("connecting", btmBleConnect(address)))
                return false;

            const auto connected = [&]
            {
                return FindConnection(connection, [&address](const BtdrvBleConnectionInfo &info) { return std::memcmp(&info.addr, &address, sizeof(address)) == 0; });
            };
            if (WaitUntil(ConnectTimeoutMs, connected))
                return true;

            // Going to sleep does not cancel the request: a connection it still opens has to be closed.
            for (u64 waited_ms = 0; waited_ms < ConnectSettleMs; waited_ms += PollIntervalMs)
            {
                svcSleepThread(PollIntervalMs * 1000000);
                if (connected())
                    return true;
            }

            syscon::logger::LogError("Bluetooth: the pad did not accept the connection");
            return false;
        }

        // The list stays unreadable until the console has explored the pad.
        bool FindService(u32 connection, BtmGattService *service)
        {
            const bool found = WaitUntil(DiscoveryTimeoutMs, [&]
                                         {
                BtmGattService services[8];
                u8 count = 0;
                if (R_FAILED(btmGetGattServices(connection, services, std::size(services), &count)))
                    return false;

                const auto end = services + std::min<u8>(count, std::size(services));
                const auto match = std::find_if(services, end, [](const BtmGattService &candidate)
                                                { return std::memcmp(&candidate.uuid, &Switch2ProBluetoothLink::ServiceUuid, sizeof(candidate.uuid)) == 0; });
                if (match == end)
                    return false;

                *service = *match;
                return true; });

            if (!found)
            {
                syscon::logger::LogError("Bluetooth: the pad's controller service was not found");
                return false;
            }

            Pause(DiscoverySettleMs);
            return true;
        }

        bool ConfigureMtu(u32 connection)
        {
            if (!Check("configuring the MTU", btmConfigureBleMtu(connection, WantedMtu)))
                return false;

            u16 mtu = 0;
            if (WaitUntil(MtuTimeoutMs, [&] { return R_SUCCEEDED(btmGetBleMtu(connection, &mtu)) && mtu >= Switch2ProBluetoothLink::MinimumMtu; }))
                return true;

            syscon::logger::LogError("Bluetooth: MTU too small (%d)", mtu);
            return false;
        }

        // btdrv's SetBleConnectionParameter. btm sets the flag too when it changes a live connection.
        void RequestFastLink(const BtdrvAddress &address)
        {
            const struct
            {
                BtdrvAddress address;
                u8 flag;
                u8 pad;
                BtdrvBleConnectionParameter parameter;
            } in{address, 1, 0, FastLink};

            Check("requesting a faster connection", serviceDispatchIn(&g_btdrv, 51, in));
        }

        // The console sets the interval again on its own, for instance when a Joy-Con connects.
        class SpeedKeeper
        {
        public:
            SpeedKeeper(const BtdrvAddress &address, u64 now)
                : m_address(address),
                  m_checked(now)
            {
                RequestFastLink(m_address);
            }

            void Update(u64 now, u32 count)
            {
                if (now - m_checked < SpeedCheckMs || count == m_count)
                    return;

                const u64 report_ms = (now - m_checked) / (count - m_count);
                m_checked = now;
                m_count = count;

                const bool slow = report_ms > SlowReportMs;
                if (!m_logged || slow != m_slow)
                    syscon::logger::LogInfo("Bluetooth: one report every %d ms", static_cast<int>(report_ms));
                m_logged = true;
                m_slow = slow;

                if (!slow)
                {
                    m_requests = 0;
                }
                else if (m_requests < MaxSpeedRequests)
                {
                    m_requests++;
                    RequestFastLink(m_address);
                }
                else if (m_requests == MaxSpeedRequests)
                {
                    m_requests++;
                    syscon::logger::LogWarning("Bluetooth: the console keeps the connection slow");
                }
            }

        private:
            const BtdrvAddress m_address;
            u64 m_checked;
            u32 m_count{0};
            int m_requests{0};
            bool m_slow{false};
            bool m_logged{false};
        };

        void Monitor(const BtdrvAddress &address, u32 connection, const Switch2ProBluetoothLink &link)
        {
            const u64 started = NowMs();
            SpeedKeeper speed(address, started);
            u64 last_change = started;
            u64 next_statistics = started + StatisticsPeriodMs;
            u32 last_count = 0;
            s32 worst_delay_ms = 0;

            while (g_running && g_awake)
            {
                const u64 now = NowMs();
                const u32 count = link.GetReportCount();
                worst_delay_ms = std::max(worst_delay_ms, link.GetReportDelayMs());

                speed.Update(now, count);

                if (count != last_count)
                {
                    last_count = count;
                    last_change = now;
                }

                if (now >= next_statistics)
                {
                    next_statistics = UINT64_MAX;
                    syscon::logger::LogInfo("Bluetooth: %d reports in the first %d s, delay %d ms, worst %d ms", static_cast<int>(count), static_cast<int>((now - started) / 1000), static_cast<int>(link.GetReportDelayMs()), static_cast<int>(worst_delay_ms));
                }

                if (!IsConnected(connection))
                {
                    syscon::logger::LogInfo("Bluetooth: the pad disconnected after %d s and %d reports", static_cast<int>((now - started) / 1000), static_cast<int>(count));
                    return;
                }

                if (now - last_change >= SilenceTimeoutMs)
                {
                    syscon::logger::LogError("Bluetooth: no report for %d s (%d received), dropping the pad", static_cast<int>(SilenceTimeoutMs / 1000), static_cast<int>(count));
                    return;
                }

                svcSleepThread(PollIntervalMs * 1000000);
            }
        }

        void Play(const BtdrvAddress &address, u32 connection, const BtmGattService &service)
        {
            ControllerConfig config;
            if (::syscon::config::LoadControllerConfig(CONFIG_FULLPATH, &config, Switch2ProController::VendorId, Switch2ProController::ProductId, false, "switch2pro") != 0 ||
                config.driver != "switch2pro")
            {
                syscon::logger::LogError("Bluetooth: config.ini has no [switch2pro] profile - pad ignored");
                return;
            }

            const auto link = std::make_shared<Switch2ProBluetoothLink>(connection, &g_ble_event, service);
            if (!link->SubscribeReplies())
                return;

            auto controller = std::make_unique<Switch2ProController>(std::make_unique<Switch2ProBluetoothDevice>(link), config,
                                                                     std::make_unique<syscon::logger::Logger>(), Switch2ProController::Transport::Bluetooth);
            if (R_FAILED(controllers::Insert(std::move(controller), false)))
                return;

            // The reports come last: from here on the handler's thread is the one reading the link.
            if (link->SubscribeReports())
                Monitor(address, connection, *link);

            controllers::RemoveNonUsb(Switch2ProController::VendorId, Switch2ProController::ProductId);
        }

        void RunSession(const BtdrvAddress &address)
        {
            syscon::logger::LogInfo("Bluetooth: Switch 2 Pro Controller found, connecting ...");

            u32 connection;
            if (!Connect(address, &connection))
                return;

            BtmGattService service;
            if (FindService(connection, &service) && ConfigureMtu(connection))
            {
                const BtmBleDataPath path{.unk_x0 = 0, .pad = {}, .uuid = service.uuid};
                if (Check("registering the data path", btmRegisterBleGattDataPath(&path)))
                {
                    Play(address, connection, service);
                    Check("unregistering the data path", btmUnregisterBleGattDataPath(&path));
                }
            }

            if (IsConnected(connection))
                Check("disconnecting", btmBleDisconnect(connection));
        }

        void ThreadFunc(void *arg)
        {
            (void)arg;

            if (!OpenServices())
                return;

            syscon::logger::LogInfo("Bluetooth: ready, hold SYNC on a Switch 2 Pro Controller to connect it");

            while (g_running)
            {
                if (!g_awake)
                {
                    svcSleepThread(PollIntervalMs * 1000000);
                    continue;
                }

                BtdrvAddress address;
                if (!controllers::IsAtControllerLimit() && Scan(&address))
                    RunSession(address);
                else
                    Pause(ScanPauseMs);
            }

            CloseServices();
        }
    } // namespace

    void Initialize(const config::GlobalConfig &globalConfig)
    {
        if (!globalConfig.switch2pro_bluetooth)
            return;

        Result rc = threadCreate(&g_thread, &ThreadFunc, nullptr, g_thread_stack, sizeof(g_thread_stack), 0x2C, -2);
        if (R_FAILED(rc))
        {
            g_thread = Thread{};
            syscon::logger::LogError("Bluetooth: threadCreate failed (0x%08X)", rc);
            return;
        }

        g_running = true;
        rc = threadStart(&g_thread);
        if (R_FAILED(rc))
        {
            g_running = false;
            threadClose(&g_thread);
            g_thread = Thread{};
            syscon::logger::LogError("Bluetooth: threadStart failed (0x%08X)", rc);
        }
    }

    void Exit()
    {
        if (!g_running)
            return;

        g_running = false;
        threadWaitForExit(&g_thread);
        threadClose(&g_thread);
        g_thread = Thread{};
    }

    void OnSleep()
    {
        g_awake = false;
    }

    void OnWake()
    {
        g_awake = true;
    }
} // namespace syscon::bluetooth
