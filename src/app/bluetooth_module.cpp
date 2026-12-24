#include "bluetooth_module.h"

#include <switch.h>
#include "logger.h"
#include "controller_handler.h"
#include "Switch2ProBluetoothDevice.h"
#include "drivers/Switch2ProController.h"

#include <algorithm>
#include <atomic>
#include <cstring>
#include <memory>
#include <optional>
#include <span>
#include <vector>

using namespace controllerlib;

namespace syscon::bluetooth
{
    namespace
    {
        using Model = Switch2ProController::Model;

        constexpr u64 PollIntervalMs = 100;

        /*
            Scanning shares the radio with the Joy-Cons, so it only runs part of the time. The console
            looks for one model at a time, and took 0.8 s to report a pad.
        */
        constexpr u64 ScanMs = 1500;
        constexpr u64 ScanSettleMs = 200;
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

        alignas(0x1000) u8 g_thread_stack[0x4000];
        Thread g_thread{};
        std::atomic<bool> g_running{false};
        std::atomic<bool> g_awake{true};
        Event g_ble_event{};
        Switch2ProBluetoothEvents g_ble_events(&g_ble_event);
        Service g_btdrv{};

        u64 NowMs()
        {
            return armTicksToNs(armGetSystemTick()) / 1000000;
        }

        const char *GetName(Model model)
        {
            switch (model)
            {
                case Model::JoyConLeft:
                    return "Joy-Con 2 (L)";
                case Model::JoyConRight:
                    return "Joy-Con 2 (R)";
                case Model::Pro:
                    break;
            }
            return "Switch 2 Pro Controller";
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
            SpeedKeeper(Model model, const BtdrvAddress &address, u64 now, u32 count)
                : m_model(model),
                  m_address(address),
                  m_checked(now),
                  m_count(count)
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
                    syscon::logger::LogInfo("Bluetooth: %s: one report every %d ms", GetName(m_model), static_cast<int>(report_ms));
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
                    syscon::logger::LogWarning("Bluetooth: %s: the console keeps the connection slow", GetName(m_model));
                }
            }

        private:
            const Model m_model;
            const BtdrvAddress m_address;
            u64 m_checked;
            u32 m_count;
            int m_requests{0};
            bool m_slow{false};
            bool m_logged{false};
        };

        // Watches a pad in play.
        class PadMonitor
        {
        public:
            PadMonitor(Model model, const BtdrvAddress &address, u32 connection, const Switch2ProBluetoothLink &link)
                : m_model(model),
                  m_connection(connection),
                  m_link(link),
                  m_started(NowMs()),
                  m_first_count(link.GetReportCount()),
                  m_speed(model, address, m_started, m_first_count),
                  m_last_change(m_started),
                  m_last_count(m_first_count)
            {
            }

            // False once the pad is gone.
            bool Update()
            {
                const u64 now = NowMs();
                const u64 played_ms = now - m_started;
                const u32 count = m_link.GetReportCount();
                m_worst_delay_ms = std::max(m_worst_delay_ms, m_link.GetReportDelayMs());

                m_speed.Update(now, count);

                if (count != m_last_count)
                {
                    m_last_count = count;
                    m_last_change = now;
                }

                if (!m_statistics_logged && played_ms >= StatisticsPeriodMs)
                {
                    m_statistics_logged = true;
                    syscon::logger::LogInfo("Bluetooth: %s: %d reports in the first %d s, delay %d ms, worst %d ms", GetName(m_model), static_cast<int>(count - m_first_count), static_cast<int>(played_ms / 1000), static_cast<int>(m_link.GetReportDelayMs()), static_cast<int>(m_worst_delay_ms));
                }

                if (!IsConnected(m_connection))
                {
                    syscon::logger::LogInfo("Bluetooth: %s disconnected after %d s and %d reports", GetName(m_model), static_cast<int>(played_ms / 1000), static_cast<int>(count - m_first_count));
                    return false;
                }

                if (now - m_last_change >= SilenceTimeoutMs)
                {
                    syscon::logger::LogError("Bluetooth: %s: no report for %d s (%d received), dropping it", GetName(m_model), static_cast<int>(SilenceTimeoutMs / 1000), static_cast<int>(count - m_first_count));
                    return false;
                }

                return true;
            }

        private:
            const Model m_model;
            const u32 m_connection;
            const Switch2ProBluetoothLink &m_link;
            const u64 m_started;
            const u32 m_first_count;
            SpeedKeeper m_speed;
            u64 m_last_change;
            u32 m_last_count;
            s32 m_worst_delay_ms{0};
            bool m_statistics_logged{false};
        };

        struct Pad
        {
            Model model;
            BtdrvAddress address;
            u32 connection;
            BtmGattService service;
            std::shared_ptr<Switch2ProBluetoothLink> link{};
            std::unique_ptr<PadMonitor> monitor{};
            bool lost{false};
        };

        // The connected pads, which make one controller. A Joy-Con 2 (L) comes before its (R).
        std::vector<Pad> g_pads;
        std::optional<BtmBleDataPath> g_data_path;

        bool CheckPads()
        {
            bool alive = true;
            for (Pad &pad : g_pads)
            {
                if (pad.monitor && !pad.lost)
                    pad.lost = !pad.monitor->Update();
                alive = alive && !pad.lost;
            }
            return alive;
        }

        // Gives up early when a pad in play is lost, the console goes to sleep or sys-con exits.
        template <typename Condition>
        bool WaitUntil(u64 timeout_ms, Condition &&condition)
        {
            const u64 deadline = NowMs() + timeout_ms;
            while (g_running && g_awake && CheckPads())
            {
                if (condition())
                    return true;
                if (NowMs() >= deadline)
                    return false;
                svcSleepThread(PollIntervalMs * 1000000);
            }
            return false;
        }

        void RemoveLostPads();

        // Waits for a pad being connected: the loss of the one in play does not interrupt it.
        template <typename Condition>
        bool WaitForNewPad(u64 timeout_ms, Condition &&condition)
        {
            const u64 deadline = NowMs() + timeout_ms;
            while (true)
            {
                const u64 now = NowMs();
                if (WaitUntil(now < deadline ? deadline - now : 0, condition))
                    return true;
                if (CheckPads() || !g_running || !g_awake)
                    return false;
                RemoveLostPads();
            }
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

        // A pad plays alone, except for a Joy-Con 2, which goes with the other side.
        std::span<const Model> GetWantedModels()
        {
            static constexpr Model Any[] = {Model::Pro, Model::JoyConLeft, Model::JoyConRight};
            static constexpr Model Left[] = {Model::JoyConLeft};
            static constexpr Model Right[] = {Model::JoyConRight};

            if (g_pads.empty())
                return controllers::IsAtControllerLimit() ? std::span<const Model>() : Any;
            if (g_pads.size() == 1 && g_pads[0].model == Model::JoyConLeft)
                return Right;
            if (g_pads.size() == 1 && g_pads[0].model == Model::JoyConRight)
                return Left;
            return {};
        }

        bool Scan(Model model, BtdrvAddress *address)
        {
            static bool hint_logged = false;

            // btm matches an advertisement against the company id, 0x01, these bytes, then 0x00.
            const u16 product = static_cast<u16>(model);
            const BtdrvBleAdvertisePacketParameter filter{.company_id = 0x0553, .pattern_data = {0x00, 0x03, 0x7E, 0x05, static_cast<u8>(product), static_cast<u8>(product >> 8)}};
            if (!Check("starting the scan", btmStartBleScanForGeneral(filter)))
                return false;

            const bool found = WaitUntil(ScanMs, [&]
                                         {
                BtdrvBleScanResult results[10];
                u8 count = 0;
                if (!Check("reading the scan results", btmGetBleScanResultsForGeneral(results, std::size(results), &count)))
                    return false;

                for (u8 i = 0; i < std::min<u8>(count, std::size(results)); i++)
                {
                    if (Switch2ProController::IsPairingAdvertisement(results[i].unk_x7, model))
                    {
                        *address = results[i].addr;
                        return true;
                    }

                    if (!hint_logged)
                        syscon::logger::LogInfo("Bluetooth: %s seen looking for the console it is paired with, hold its SYNC button to use it here", GetName(model));
                    hint_logged = true;
                }
                return false; });

            Check("stopping the scan", btmStopBleScanForGeneral());
            return found;
        }

        bool Connect(const BtdrvAddress &address, u32 *connection)
        {
            if (!Check("connecting", btmBleConnect(address)))
                return false;

            const auto connected = [&]
            {
                return FindConnection(connection, [&address](const BtdrvBleConnectionInfo &info) { return std::memcmp(&info.addr, &address, sizeof(address)) == 0; });
            };
            if (WaitForNewPad(ConnectTimeoutMs, connected))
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
            const bool found = WaitForNewPad(DiscoveryTimeoutMs, [&]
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

            WaitForNewPad(DiscoverySettleMs, [] { return false; });
            return true;
        }

        bool ConfigureMtu(u32 connection)
        {
            if (!Check("configuring the MTU", btmConfigureBleMtu(connection, WantedMtu)))
                return false;

            u16 mtu = 0;
            if (WaitForNewPad(MtuTimeoutMs, [&] { return R_SUCCEEDED(btmGetBleMtu(connection, &mtu)) && mtu >= Switch2ProBluetoothLink::MinimumMtu; }))
                return true;

            syscon::logger::LogError("Bluetooth: MTU too small (%d)", mtu);
            return false;
        }

        bool OpenDataPath(const BtmGattService &service)
        {
            if (g_data_path)
                return true;

            const BtmBleDataPath path{.unk_x0 = 0, .pad = {}, .uuid = service.uuid};
            if (!Check("registering the data path", btmRegisterBleGattDataPath(&path)))
                return false;
            g_data_path = path;
            return true;
        }

        void CloseDataPath()
        {
            Check("unregistering the data path", btmUnregisterBleGattDataPath(&*g_data_path));
            g_data_path.reset();
        }

        void LoseAllPads()
        {
            for (Pad &pad : g_pads)
                pad.lost = true;
        }

        // A pad that does not start is marked as lost.
        void StartController()
        {
            // The Joy-Con 2 go by the Pro Controller's section too.
            ControllerConfig config;
            if (::syscon::config::LoadControllerConfig(CONFIG_FULLPATH, &config, Switch2ProController::VendorId, Switch2ProController::ProductId, false, "switch2pro") != 0 ||
                config.driver != "switch2pro")
            {
                syscon::logger::LogError("Bluetooth: config.ini has no [switch2pro] profile - pad ignored");
                return LoseAllPads();
            }

            std::vector<Model> models;
            std::vector<std::shared_ptr<Switch2ProBluetoothLink>> links;
            for (Pad &pad : g_pads)
            {
                if (!pad.link)
                    pad.link = std::make_shared<Switch2ProBluetoothLink>(pad.model, pad.connection, g_ble_events, pad.service);
                if (!pad.link->SubscribeReplies())
                {
                    pad.lost = true;
                    return;
                }
                models.push_back(pad.model);
                links.push_back(pad.link);
            }

            auto controller = std::make_unique<Switch2ProController>(std::make_unique<Switch2ProBluetoothDevice>(std::move(links)), config,
                                                                     std::make_unique<syscon::logger::Logger>(), Switch2ProController::Transport::Bluetooth, models);
            if (R_FAILED(controllers::Insert(std::move(controller), false)))
            {
                // One that dropped meanwhile does not condemn the other.
                for (Pad &pad : g_pads)
                    pad.lost = !IsConnected(pad.connection);
                if (std::ranges::none_of(g_pads, &Pad::lost))
                    LoseAllPads();
                return;
            }

            // The reports come last: from here on the handler's thread is the one reading the links.
            for (Pad &pad : g_pads)
            {
                if (pad.link->SubscribeReports())
                    pad.monitor = std::make_unique<PadMonitor>(pad.model, pad.address, pad.connection, *pad.link);
                else
                    pad.lost = true;
            }
        }

        // From here on this thread is the one reading the links.
        void StopController()
        {
            for (Pad &pad : g_pads)
                pad.monitor.reset();
            if (!g_pads.empty())
                controllers::RemoveNonUsb(Switch2ProController::VendorId, static_cast<u16>(g_pads[0].model));
        }

        void Disconnect(u32 connection)
        {
            if (IsConnected(connection))
                Check("disconnecting", btmBleDisconnect(connection));
        }

        // The Joy-Con 2 that remains, if any, goes on alone.
        void RemoveLostPads()
        {
            while (std::ranges::any_of(g_pads, &Pad::lost))
            {
                StopController();
                if (std::ranges::all_of(g_pads, &Pad::lost))
                    CloseDataPath();

                for (const Pad &pad : g_pads)
                {
                    if (pad.lost)
                        Disconnect(pad.connection);
                }
                std::erase_if(g_pads, [](const Pad &pad) { return pad.lost; });

                if (!g_pads.empty())
                    StartController();
            }
        }

        void AddPad(Model model, const BtdrvAddress &address)
        {
            syscon::logger::LogInfo("Bluetooth: %s found, connecting ...", GetName(model));

            u32 connection;
            if (!Connect(address, &connection))
                return;

            BtmGattService service;
            if (!FindService(connection, &service) || !ConfigureMtu(connection) || !OpenDataPath(service))
            {
                Disconnect(connection);
                return;
            }

            StopController();
            g_pads.insert(model == Model::JoyConLeft ? g_pads.begin() : g_pads.end(), Pad{.model = model, .address = address, .connection = connection, .service = service});
            StartController();
        }

        bool ScanAndAddPad()
        {
            for (Model model : GetWantedModels())
            {
                BtdrvAddress address;
                if (Scan(model, &address))
                {
                    AddPad(model, address);
                    return true;
                }
                Pause(ScanSettleMs);
            }
            return false;
        }

        void ThreadFunc(void *arg)
        {
            (void)arg;

            if (!OpenServices())
                return;

            syscon::logger::LogInfo("Bluetooth: ready, hold SYNC on a Switch 2 Pro Controller or a Joy-Con 2 to connect it");

            while (g_running)
            {
                const bool awake = g_awake;
                if (!awake)
                    LoseAllPads();
                RemoveLostPads();

                if (!awake)
                    svcSleepThread(PollIntervalMs * 1000000);
                else if (!ScanAndAddPad())
                    Pause(ScanPauseMs);
            }

            LoseAllPads();
            RemoveLostPads();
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
