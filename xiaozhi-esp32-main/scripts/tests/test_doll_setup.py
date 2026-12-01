"""Exercise BLE setup generations and the board's real power-button callbacks."""
import os
import pathlib
import shutil
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]
BOARD = ROOT / "main/boards/ai-dual-eyed-doll"


def method(source, signature):
    start = source.index(signature)
    brace = source.index("{", start)
    depth, end = 1, brace + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


@unittest.skipUnless(shutil.which("c++"), "requires a host C++ compiler")
class DollSetupTests(unittest.TestCase):
    def run_cpp(self, source):
        with tempfile.TemporaryDirectory() as tmp:
            cpp = pathlib.Path(tmp) / "setup.cc"
            binary = pathlib.Path(tmp) / "setup.exe"
            cpp.write_text(source, encoding="utf-8")
            compiler = pathlib.Path(shutil.which("c++"))
            command = [str(compiler), "-std=c++17", "-I", str(ROOT / "main"),
                       str(cpp), "-o", str(binary)]
            env = os.environ.copy()
            if os.name == "nt":
                env["COMPILER_PATH"] = str(compiler.parent)
                command.append("-static")
            subprocess.run(command, env=env, check=True, timeout=30)
            subprocess.run([str(binary)], check=True, timeout=10)

    def test_session_timeout_and_stale_cloud_results(self):
        self.run_cpp(r"""
#include "setup_session.h"
#include <cassert>
int main() {
    SetupSession session;
    const auto first = session.Start(100);
    assert(first != 0 && session.Start(200) == first);
    // Already bound devices stay discoverable until a new binding or manual exit.
    assert(!session.ObserveActivation(first, false, 300, 200));
    assert(!session.ObserveActivation(first, true, 400, 350));
    assert(!session.ObserveActivation(first, false, 500, 250)); // Older response.
    assert(session.ObserveActivation(first, false, 600, 550));
    session.Stop();
    assert(!session.IsActive());
    const auto second = session.Start(1000);
    assert(second != first);
    assert(!session.ObserveActivation(first, false, 1100, 1050));
    session.ObserveWifiProvisioned(first, 1100); // Old Wi-Fi callback cannot qualify it.
    assert(!session.ObserveActivation(second, false, 1200, 1150));
    session.ObserveWifiProvisioned(second, 1300);
    assert(!session.ObserveActivation(second, false, 1400, 1250));
    assert(session.ObserveActivation(second, false, 1500, 1350));
    assert(!session.HasExpired(1000 + SetupSession::kTimeoutUs - 1));
    assert(session.HasExpired(1000 + SetupSession::kTimeoutUs));
    assert(!session.ObserveActivation(second, false,
                                      1000 + SetupSession::kTimeoutUs, 1600));
    session.Stop();
    const auto third = session.Start(2000);
    session.ObserveWifiProvisioned(third, 2000 + SetupSession::kTimeoutUs);
    assert(!session.ObserveActivation(third, false, 2100, 2050));
}
""")

    def test_ble_cleanup_defers_until_callbacks_and_connect_task_finish(self):
        source = (ROOT / "main/boards/common/blufi.cpp").read_text(encoding="utf-8")
        cleanup = method(source, "esp_err_t Blufi::deinit()").replace("Blufi::", "")
        self.run_cpp(r"""
#include <atomic>
#include <cassert>
#include <cstdint>
#include <vector>
#define CONFIG_BT_CONTROLLER_ENABLED 1
using esp_err_t = int;
constexpr int ESP_OK = 0, ESP_ERR_INVALID_STATE = -1;
constexpr int WIFI_EVENT = 1, WIFI_EVENT_SCAN_DONE = 2;
int advertising_stops = 0, scans_stopped = 0, hosts_stopped = 0, controllers_stopped = 0;
void esp_blufi_adv_stop() { ++advertising_stops; }
void esp_wifi_scan_stop() { ++scans_stopped; }
void esp_event_handler_instance_unregister(int, int, void*) { assert(false); }
struct Board {
    static Board& GetInstance() { static Board board; return board; }
    bool AllowAutomaticSetup() { return false; }
};
struct Blufi {
    std::atomic_bool inited_{true}, m_lifecycle_busy_{false};
    std::atomic_bool m_deinited{false}, m_deinit_in_progress_{false};
    std::atomic_bool m_connect_task_active_{false}, m_ble_is_connected{true};
    std::atomic<uint32_t> m_session_generation_{10}, m_event_callbacks_active_{1};
    void* m_scan_event_instance = nullptr;
    bool m_scan_in_progress = true, m_send_list_after_scan = true;
    bool m_scan_should_save_ssid = false;
    std::vector<int> m_ap_records{1, 2};
    int _host_deinit() { ++hosts_stopped; return ESP_OK; }
    void _security_deinit() {}
    int _controller_deinit() { ++controllers_stopped; return ESP_OK; }
""" + cleanup + r"""
};
int main() {
    Blufi ble;
    // No scheduler/delay stub: cleanup must return immediately to the event loop.
    assert(ble.deinit() == ESP_ERR_INVALID_STATE);
    assert(ble.m_deinited && ble.m_deinit_in_progress_ && !ble.m_lifecycle_busy_);
    assert(ble.m_session_generation_ == 11 && advertising_stops == 1 && hosts_stopped == 0);
    ble.m_event_callbacks_active_ = 0;
    ble.m_connect_task_active_ = true;
    assert(ble.deinit() == ESP_ERR_INVALID_STATE);
    assert(ble.m_session_generation_ == 11 && advertising_stops == 1);
    ble.m_connect_task_active_ = false;
    assert(ble.deinit() == ESP_OK);
    assert(!ble.inited_ && !ble.m_deinit_in_progress_ && !ble.m_ble_is_connected);
    assert(hosts_stopped == 1 && controllers_stopped == 1 && scans_stopped == 1);
    assert(ble.m_ap_records.empty() && !ble.m_send_list_after_scan);
    assert(ble.deinit() == ESP_OK && hosts_stopped == 1);
}
""")

    def test_ble_identity_matches_cloud_ids_and_setup_mode(self):
        source = (ROOT / "main/boards/common/blufi.cpp").read_text(encoding="utf-8")
        functions = "\n".join(method(source, signature) for signature in (
            "int HexValue(", "bool ParseUuid(", "bool ParseMacAddress(",
            "esp_err_t ConfigureBlufiIdentityScanResponse("))
        self.run_cpp(r"""
#include <cassert>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>
#define ESP_LOGE(...) (void)0
using esp_err_t = int;
constexpr int ESP_OK = 0, ESP_ERR_INVALID_ARG = -1;
enum class BleSetupMode : uint8_t { BIND_ONLY = 0, WIFI_PROVISION_AND_BIND = 1 };
uint8_t blufi_identity_scan_rsp[30] = {};
std::vector<uint8_t> packet;
struct Board {
    std::string uuid = "00112233-4455-6677-8899-aabbccddeeff";
    static Board& GetInstance() { static Board board; return board; }
    std::string GetUuid() { return uuid; }
};
struct SystemInfo { static std::string GetMacAddress() { return "AA:BB:CC:DD:EE:FF"; } };
int esp_ble_gap_config_scan_rsp_data_raw(uint8_t* bytes, size_t count) {
    packet.assign(bytes, bytes + count); return ESP_OK;
}
""" + functions + r"""
int main() {
    assert(ConfigureBlufiIdentityScanResponse(BleSetupMode::BIND_ONLY) == ESP_OK);
    assert(packet.size() == 30 && packet[0] == 29 && packet[1] == 0x16);
    assert(packet[2] == 0xff && packet[3] == 0xff);
    assert(packet[4] == 1 && packet[5] == 2 && packet[6] == 7 && packet[29] == 0);
    const uint8_t mac[] = {0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff};
    assert(memcmp(packet.data() + 7, mac, sizeof(mac)) == 0);
    for (int i = 0; i < 16; ++i) assert(packet[i + 13] == i * 0x11);
    assert(ConfigureBlufiIdentityScanResponse(BleSetupMode::WIFI_PROVISION_AND_BIND) == ESP_OK);
    assert(packet[29] == 1);
    uint8_t uuid[16] = {}, addr[6] = {};
    assert(!ParseUuid("00112233-4455-6677-8899-aabbccddeefg", uuid));
    assert(!ParseUuid("00112233-4455-6677-8899-aabbccddeeff00", uuid));
    assert(!ParseMacAddress("AA:BB:CC:DD:EE", addr));
    assert(!ParseMacAddress("AA:BB:CC:DD:EE:FG", addr));
    Board::GetInstance().uuid = "invalid";
    assert(ConfigureBlufiIdentityScanResponse(BleSetupMode::BIND_ONLY) == ESP_ERR_INVALID_ARG);
}
""")

    def test_power_on_qualification_and_click_actions(self):
        source = (BOARD / "ai_dual_eyed_doll_board.cc").read_text(encoding="utf-8")
        functions = "\n".join(method(source, signature) for signature in (
            "void InitializeButtons()", "bool QualifyPowerOn()"))
        self.run_cpp(r"""
#include <atomic>
#include <cassert>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>
#define ESP_LOGI(...) (void)0
constexpr int BOOT_BUTTON_GPIO = 8, POWER_BUTTON_ACTIVE_LEVEL = 1;
constexpr int POWER_BUTTON_HOLD_MS = 3000, POWER_BUTTON_POLL_MS = 20;
constexpr int ESP_SLEEP_WAKEUP_EXT0 = 2, ESP_RST_POWERON = 1;
int pin = 1, reason = ESP_RST_POWERON;
int64_t now = 0, release_at = -1;
unsigned wakeups = 0;
int gpio_get_level(int) { return release_at >= 0 && now >= release_at ? 0 : pin; }
int64_t esp_timer_get_time() { return now; }
int esp_reset_reason() { return reason; }
unsigned esp_sleep_get_wakeup_causes() { return wakeups; }
int pdMS_TO_TICKS(int ms) { return ms; }
void vTaskDelay(int ms) { now += ms * 1000LL; }
enum class NetworkType { WIFI, ML307 };
enum class BleSetupMode { BIND_ONLY, WIFI_PROVISION_AND_BIND };
struct Button {
    std::function<void()> down, up, click, twice, triple, hold;
    Button(int gpio, bool high, int duration) {
        assert(gpio == 8 && high && duration == 3000);
    }
    void OnPressDown(std::function<void()> cb) { down = cb; }
    void OnPressUp(std::function<void()> cb) { up = cb; }
    void OnClick(std::function<void()> cb) { click = cb; }
    void OnDoubleClick(std::function<void()> cb) { twice = cb; }
    void OnMultipleClick(std::function<void()> cb, int count) { assert(count == 3); triple = cb; }
    void OnLongPress(std::function<void()> cb) { hold = cb; }
};
struct Application {
    int chats = 0;
    std::vector<BleSetupMode> modes;
    std::vector<std::function<void()>> tasks;
    static Application& GetInstance() { static Application app; return app; }
    void Schedule(std::function<void()> cb) { tasks.push_back(cb); }
    void ToggleChatState() { ++chats; }
    void ToggleSetupMode(BleSetupMode mode) { modes.push_back(mode); }
    void Run() { auto pending = std::move(tasks); tasks.clear(); for (auto& cb : pending) cb(); }
};
struct Doll {
    std::unique_ptr<Button> boot_button_;
    bool power_button_released_ = false, power_press_accepted_ = false;
    std::atomic_bool shutting_down_{false};
    NetworkType network = NetworkType::ML307;
    int switches = 0, shutdowns = 0;
    NetworkType GetNetworkType() { return network; }
    void SwitchNetworkType() { ++switches; }
    void Shutdown() { ++shutdowns; }
""" + functions + r"""
};
int main() {
    Doll board;
    now = 0; release_at = 2000000;
    assert(!board.QualifyPowerOn()); // Short cold-start press stays off.
    now = 0; release_at = -1;
    assert(board.QualifyPowerOn() && now == 3000000);
    pin = 0; reason = 3; now = 0;
    assert(board.QualifyPowerOn() && now == 0); // Software reboot after switching networks.
    wakeups = 1U << ESP_SLEEP_WAKEUP_EXT0;
    assert(!board.QualifyPowerOn()); // Deep sleep always requalifies the press.
    pin = 1; now = 0;
    assert(board.QualifyPowerOn());
    board.InitializeButtons();
    auto& button = *board.boot_button_;
    auto& app = Application::GetInstance();
    button.down(); button.hold(); button.click(); button.up(); app.Run();
    assert(board.shutdowns == 0 && app.chats == 0); // Initial held press is ignored.
    button.down(); button.up(); button.click();
    assert(app.chats == 0); // Callbacks schedule application mutations.
    app.Run(); assert(app.chats == 1);
    button.down(); button.up(); button.twice(); app.Run();
    assert(app.modes.back() == BleSetupMode::BIND_ONLY);
    board.network = NetworkType::WIFI;
    button.down(); button.up(); button.twice(); app.Run();
    assert(app.modes.back() == BleSetupMode::WIFI_PROVISION_AND_BIND);
    button.down(); button.up(); button.triple(); app.Run();
    assert(board.switches == 1);
    button.down(); button.hold(); button.hold();
    button.click(); button.twice(); button.triple(); app.Run();
    assert(board.shutdowns == 1 && board.switches == 1 && app.chats == 1);
}
""")


if __name__ == "__main__":
    unittest.main()
