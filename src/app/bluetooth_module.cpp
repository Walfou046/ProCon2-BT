#include "bluetooth_module.h"

#include <switch.h>
#include "logger.h"
#include "controller_handler.h"
#include "Switch2ProBluetoothDevice.h"
#include "drivers/Switch2ProController.h"

#include <algorithm>
#include <array>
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

        // The most Bluetooth LE connections btm accepts.
        constexpr size_t MaxPads = 4;

        constexpr u64 PollIntervalMs = 100;

        /*
            Scanning shares the radio with the Joy-Cons, so it only runs part of the time. The console
            looks for one model at a time, and took 0.8 s to report a pad.
        */
        constexpr u64 ScanMs = 1500;
        constexpr u64 ScanSettleMs = 200;
        constexpr u64 ScanPauseMs = 5000;
        // How long a controller in play shares the radio with the search for another one.
        constexpr u64 SearchMs = 3 * 60 * 1000;

        constexpr u64 ConnectTimeoutMs = 15000;
        constexpr u64 ConnectSettleMs = 1000;
        constexpr u64 DiscoveryTimeoutMs = 15000;
        constexpr u64 DiscoverySettleMs = 500;
        constexpr u64 MtuTimeoutMs = 5000;
        constexpr u16 WantedMtu = 0x200;

        // The pad never stops sending reports, even at rest.
        constexpr u64 SilenceTimeoutMs = 3000;
        // Creating the virtual pad may keep the input thread busy for a second.
        constexpr u64 UnreadReportMs = 3000;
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
        /*
            With the console's own controllers around, one report per interval is enough: left to itself a
            Pro Controller sent five, a third of the radio time.
        */
        constexpr BtdrvBleConnectionParameter SharedFastLink{
            .min_conn_interval = FastLink.min_conn_interval,
            .max_conn_interval = FastLink.max_conn_interval,
            .min_ce_length = 0,
            .max_ce_length = 4, // 0.625 ms units
            .slave_latency = FastLink.slave_latency,
            .supervision_tout = FastLink.supervision_tout,
        };
        constexpr u64 SlowReportMs = 20;
        constexpr u64 SpeedCheckMs = 5000;
        constexpr int MaxSpeedRequests = 5;

        alignas(0x1000) u8 g_thread_stack[0x4000];
        Thread g_thread{};
        // Ahead of the input threads (41): the console waits for its events to be taken.
        constexpr int EventsThreadPriority = 40;
        constexpr u64 EventsTimeoutNs = 100ULL * 1000 * 1000;
        alignas(0x1000) u8 g_events_thread_stack[0x2000];
        Thread g_events_thread{};
        std::atomic<bool> g_dispatching{false};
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
            BtdrvBleConnectionInfo connections[MaxPads];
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

        /*
            The console's own controllers, which share the radio with these pads. It makes room for each one
            that joins, and a Joy-Con seldom comes alone: until they settle, the radio is left to them.
        */
        class OtherControllers
        {
        public:
            void Update()
            {
                const u64 now = NowMs();
                if (now - m_updated < UpdateMs)
                    return;
                m_updated = now;

                static BtmConnectedDeviceV13 devices[10];
                s32 count = 0;
                if (!Check("listing the other controllers", btmGetDeviceCondition(BtmProfile_Hid, devices, std::size(devices), &count)) || count == m_count)
                    return;

                if (m_count)
                    m_settled_at = now + SettleMs;
                m_count = count;

                syscon::logger::LogInfo("Bluetooth: %d other controllers connected", static_cast<int>(count));
                for (const BtmConnectedDeviceV13 &device : std::span(devices).first(std::clamp<s32>(count, 0, std::size(devices))))
                    syscon::logger::LogInfo("Bluetooth: - %.*s", static_cast<int>(sizeof(device.name)), device.name);
            }

            bool AreSettling() const { return NowMs() < m_settled_at; }
            bool Any() const { return m_count.value_or(0) != 0; }

        private:
            static constexpr u64 UpdateMs = 500;
            static constexpr u64 SettleMs = 15000;

            std::optional<s32> m_count{};
            u64 m_updated{0};
            u64 m_settled_at{0};
        };

        OtherControllers g_others;

        // btdrv's SetBleConnectionParameter. btm sets the flag too when it changes a live connection.
        void RequestFastLink(const BtdrvAddress &address)
        {
            const struct
            {
                BtdrvAddress address;
                u8 flag;
                u8 pad;
                BtdrvBleConnectionParameter parameter;
            } in{address, 1, 0, g_others.Any() ? SharedFastLink : FastLink};

            Check("requesting a faster connection", serviceDispatchIn(&g_btdrv, 51, in));
        }

        // The console sets the interval again on its own, to make room for a controller that joins.
        class SpeedKeeper
        {
        public:
            SpeedKeeper(Model model, const BtdrvAddress &address, u64 now, u32 count)
                : m_model(model),
                  m_address(address),
                  m_checked(now),
                  m_count(count)
            {
            }

            void Update(u64 now, u32 count)
            {
                const bool yielding = g_others.AreSettling();
                if (!yielding && m_yielding)
                {
                    m_requests = 0;
                    RequestFastLink(m_address);
                }
                m_yielding = yielding;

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
                    m_requests = 0;
                if (!slow || m_yielding)
                    return;

                if (m_requests < MaxSpeedRequests)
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
            // The first request goes out as soon as nothing holds it back.
            bool m_yielding{true};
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

                if (!m_unread_logged && m_link.GetUnreadMs() >= UnreadReportMs)
                {
                    m_unread_logged = true;
                    syscon::logger::LogWarning("Bluetooth: %s: its reports arrive, but the input thread has been stuck for %d s", GetName(m_model), static_cast<int>(UnreadReportMs / 1000));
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
            bool m_unread_logged{false};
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

        // A Pro Controller, a Joy-Con 2 alone, or a (L) followed by a (R).
        struct Controller
        {
            std::vector<Pad> pads{};
            // Empty while the controller is not in play.
            std::optional<u32> id{};

            bool HasLostPad() const { return std::ranges::any_of(pads, &Pad::lost); }
            bool IsHalf(Model model) const { return pads.size() == 1 && pads[0].model == model; }
        };

        std::vector<Controller> g_controllers;
        std::optional<BtmBleDataPath> g_data_path;
        u64 g_search_end = 0;

        size_t CountPads()
        {
            size_t count = 0;
            for (const Controller &controller : g_controllers)
                count += controller.pads.size();
            return count;
        }

        bool CheckPads()
        {
            for (Controller &controller : g_controllers)
            {
                for (Pad &pad : controller.pads)
                {
                    if (pad.monitor && !pad.lost)
                        pad.lost = !pad.monitor->Update();
                }
            }
            return std::ranges::none_of(g_controllers, &Controller::HasLostPad);
        }

        // Gives up early when a pad in play is lost, the console goes to sleep or sys-con exits.
        template <typename Condition>
        bool WaitUntil(u64 timeout_ms, Condition &&condition)
        {
            const u64 deadline = NowMs() + timeout_ms;
            while (g_running && g_awake && CheckPads())
            {
                g_others.Update();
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

        // The Joy-Con 2 that a new one of this model would complete.
        Controller *FindOtherHalf(Model model)
        {
            if (model == Model::Pro)
                return nullptr;

            const Model other = model == Model::JoyConLeft ? Model::JoyConRight : Model::JoyConLeft;
            const auto found = std::ranges::find_if(g_controllers, [other](const Controller &controller) { return controller.IsHalf(other); });
            return found == g_controllers.end() ? nullptr : &*found;
        }

        void ExtendSearch()
        {
            g_search_end = NowMs() + SearchMs;
        }

        // Every pad but the Joy-Con 2 (L) has a C button, which does nothing else unless it is mapped.
        bool IsSearchOpen()
        {
            static bool open = false;

            bool requested = false;
            for (Controller &controller : g_controllers)
            {
                for (Pad &pad : controller.pads)
                    requested = pad.link->TakeCPressed() || requested;
            }
            if (requested)
                ExtendSearch();

            const bool was_open = open;
            open = NowMs() < g_search_end;
            if (open != was_open)
                syscon::logger::LogInfo("Bluetooth: %s", open ? "looking for more controllers" : "no longer looking for more controllers, press C to start again");
            return open;
        }

        /*
            What the next search looks for: everything while nothing is connected, then one model at a
            time, to leave the radio to the pads in play. A Joy-Con 2 alone never stops waiting for its
            other half, which gets every other search.
        */
        std::vector<Model> GetWantedModels()
        {
            static constexpr std::array AllModels = {Model::Pro, Model::JoyConLeft, Model::JoyConRight};
            static size_t turn = 0;
            static bool missing_half_searched = false;

            const bool has_room = !controllers::IsAtControllerLimit();
            if (g_controllers.empty())
                return has_room ? std::vector<Model>(AllModels.begin(), AllModels.end()) : std::vector<Model>();

            const bool wants_more = IsSearchOpen() && has_room;
            if (CountPads() == MaxPads)
                return {};

            const auto missing = std::ranges::find_if(AllModels, &FindOtherHalf);
            missing_half_searched = missing != AllModels.end() && (!wants_more || !missing_half_searched);
            if (missing_half_searched)
                return {*missing};
            if (!wants_more)
                return {};

            do
                turn = (turn + 1) % AllModels.size();
            while (missing != AllModels.end() && AllModels[turn] == *missing);
            return {AllModels[turn]};
        }

        bool Scan(Model model, BtdrvAddress *address)
        {
            static bool hint_logged = false;

            // btm matches an advertisement against the company id, 0x01, these bytes, then 0x00.
            const u16 product = static_cast<u16>(model);
            const BtdrvBleAdvertisePacketParameter filter{.company_id = 0x0553, .pattern_data = {0x00, 0x03, 0x7E, 0x05, static_cast<u8>(product), static_cast<u8>(product >> 8)}};
            if (!Check("starting the scan", btmStartBleScanForGeneral(filter)))
                return false;

            bool found = false;
            WaitUntil(ScanMs, [&]
                      {
                if (g_others.AreSettling())
                    return true;

                BtdrvBleScanResult results[10];
                u8 count = 0;
                if (!Check("reading the scan results", btmGetBleScanResultsForGeneral(results, std::size(results), &count)))
                    return false;

                for (u8 i = 0; i < std::min<u8>(count, std::size(results)); i++)
                {
                    if (Switch2ProController::IsPairingAdvertisement(results[i].unk_x7, model))
                    {
                        *address = results[i].addr;
                        found = true;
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

        void LosePads(Controller &controller)
        {
            for (Pad &pad : controller.pads)
                pad.lost = true;
        }

        void LoseAllPads()
        {
            std::ranges::for_each(g_controllers, &LosePads);
        }

        // A pad that does not start is marked as lost.
        void StartController(Controller &controller)
        {
            // The Joy-Con 2 go by the Pro Controller's section too.
            ControllerConfig config;
            if (::syscon::config::LoadControllerConfig(CONFIG_FULLPATH, &config, Switch2ProController::VendorId, Switch2ProController::ProductId, false, "switch2pro") != 0 ||
                config.driver != "switch2pro")
            {
                syscon::logger::LogError("Bluetooth: config.ini has no [switch2pro] profile - pad ignored");
                return LosePads(controller);
            }

            std::vector<Model> models;
            std::vector<std::shared_ptr<Switch2ProBluetoothLink>> links;
            for (Pad &pad : controller.pads)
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

            auto driver = std::make_unique<Switch2ProController>(std::make_unique<Switch2ProBluetoothDevice>(std::move(links)), config,
                                                                 std::make_unique<syscon::logger::Logger>(), Switch2ProController::Transport::Bluetooth, models);
            u32 id;
            if (R_FAILED(controllers::InsertNonUsb(std::move(driver), &id)))
            {
                // One that dropped meanwhile does not condemn the other.
                for (Pad &pad : controller.pads)
                    pad.lost = !IsConnected(pad.connection);
                if (!controller.HasLostPad())
                    LosePads(controller);
                return;
            }
            controller.id = id;

            // The reports come last: from here on the handler's thread is the one reading the links.
            for (Pad &pad : controller.pads)
            {
                if (pad.link->SubscribeReports())
                    pad.monitor = std::make_unique<PadMonitor>(pad.model, pad.address, pad.connection, *pad.link);
                else
                    pad.lost = true;
            }
        }

        // From here on this thread is the one reading the links.
        void StopController(Controller &controller)
        {
            for (Pad &pad : controller.pads)
                pad.monitor.reset();
            if (controller.id)
                controllers::RemoveNonUsb(*controller.id);
            controller.id.reset();
        }

        void Disconnect(u32 connection)
        {
            if (IsConnected(connection))
                Check("disconnecting", btmBleDisconnect(connection));
        }

        // Two pairs that each lost a half can leave a (L) and a (R).
        void MergeHalves()
        {
            const auto left = std::ranges::find_if(g_controllers, [](const Controller &controller) { return controller.IsHalf(Model::JoyConLeft); });
            const auto right = std::ranges::find_if(g_controllers, [](const Controller &controller) { return controller.IsHalf(Model::JoyConRight); });
            if (left == g_controllers.end() || right == g_controllers.end())
                return;

            StopController(*left);
            StopController(*right);
            left->pads.push_back(std::move(right->pads.front()));
            g_controllers.erase(right);
        }

        // The Joy-Con 2 that remains of a pair goes on alone.
        void RemoveLostPads()
        {
            while (std::ranges::any_of(g_controllers, &Controller::HasLostPad))
            {
                std::vector<u32> lost;
                for (Controller &controller : g_controllers)
                {
                    if (!controller.HasLostPad())
                        continue;

                    StopController(controller);
                    for (const Pad &pad : controller.pads)
                    {
                        if (pad.lost)
                            lost.push_back(pad.connection);
                    }
                    std::erase_if(controller.pads, [](const Pad &pad) { return pad.lost; });
                }
                std::erase_if(g_controllers, [](const Controller &controller) { return controller.pads.empty(); });

                if (g_controllers.empty())
                    CloseDataPath();
                std::ranges::for_each(lost, &Disconnect);
                ExtendSearch();

                MergeHalves();
                for (Controller &controller : g_controllers)
                {
                    if (!controller.id)
                        StartController(controller);
                }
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

            Controller *controller = FindOtherHalf(model);
            if (controller != nullptr)
                StopController(*controller);
            else
                controller = &g_controllers.emplace_back();

            std::vector<Pad> &pads = controller->pads;
            pads.insert(model == Model::JoyConLeft ? pads.begin() : pads.end(), Pad{.model = model, .address = address, .connection = connection, .service = service});
            StartController(*controller);
            ExtendSearch();
        }

        bool ScanAndAddPad()
        {
            for (Model model : GetWantedModels())
            {
                if (g_others.AreSettling())
                    return false;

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

        void EventsThreadFunc(void *arg)
        {
            (void)arg;
            while (g_dispatching)
                g_ble_events.Dispatch(EventsTimeoutNs);
        }

        bool StartEventsThread()
        {
            if (!Check("creating the events thread", threadCreate(&g_events_thread, &EventsThreadFunc, nullptr, g_events_thread_stack, sizeof(g_events_thread_stack), EventsThreadPriority, -2)))
                return false;

            g_dispatching = true;
            if (Check("starting the events thread", threadStart(&g_events_thread)))
                return true;
            threadClose(&g_events_thread);
            return false;
        }

        void StopEventsThread()
        {
            g_dispatching = false;
            threadWaitForExit(&g_events_thread);
            threadClose(&g_events_thread);
        }

        void ThreadFunc(void *arg)
        {
            (void)arg;

            if (!OpenServices())
                return;
            if (!StartEventsThread())
                return CloseServices();

            syscon::logger::LogInfo("Bluetooth: ready, hold SYNC on a Switch 2 Pro Controller or a Joy-Con 2 to connect it");

            while (g_running)
            {
                const bool awake = g_awake;
                if (!awake)
                    LoseAllPads();
                RemoveLostPads();

                if (!awake)
                {
                    svcSleepThread(PollIntervalMs * 1000000);
                    continue;
                }

                if (!ScanAndAddPad())
                    Pause(ScanPauseMs);
            }

            LoseAllPads();
            RemoveLostPads();
            StopEventsThread();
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
