"""验证双眼板的触摸、摇晃反馈及 USB 供电下的充电状态。"""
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
class DollInputTests(unittest.TestCase):
    def run_cpp(self, harness):
        with tempfile.TemporaryDirectory() as tmp:
            cpp = pathlib.Path(tmp) / "doll-inputs.cc"
            binary = pathlib.Path(tmp) / "doll-inputs.exe"
            cpp.write_text(harness, encoding="utf-8")
            compiler = pathlib.Path(shutil.which("c++"))
            command = [str(compiler), "-std=c++17", str(cpp), "-o", str(binary)]
            env = os.environ.copy()
            if os.name == "nt":
                # 为独立测试程序静态链接 MinGW 运行库。
                env["COMPILER_PATH"] = str(compiler.parent)
                command.append("-static")
            subprocess.run(command, env=env, check=True, timeout=30)
            subprocess.run([str(binary)], check=True, timeout=30)

    def test_touch_and_charger_transitions(self):
        source = (BOARD / "ai_dual_eyed_doll_board.cc").read_text(encoding="utf-8")
        config = (BOARD / "config.h").read_text(encoding="utf-8")
        config = "\n".join(line for line in config.splitlines()
                           if not line.startswith("#include"))
        functions = "\n".join(method(source, signature) for signature in (
            "void PollTouches()", "void UpdateBatteryStatus()",
            "int ReadBatteryVoltage()", "int CalculateBatteryPercentage(",
            "virtual bool GetBatteryLevel("))
        functions = functions.replace(" override", "")
        harness = r'''
#include <atomic>
#include <cassert>
#include <cstdint>
#include <vector>
#define ESP_LOGI(...) (void)0
using gpio_num_t = int;
constexpr int GPIO_NUM_16 = 16, GPIO_NUM_17 = 17, GPIO_NUM_41 = 41;
constexpr uint32_t IO_EXPANDER_PIN_NUM_2 = 1 << 2, IO_EXPANDER_PIN_NUM_3 = 1 << 3;
constexpr int ADC_CHANNEL_2 = 2, ESP_OK = 0;
int pins[49] = {};
int64_t now_us = 0;
int gpio_get_level(int pin) { return pins[pin]; }
int64_t esp_timer_get_time() { return now_us; }
bool read_ok = true;
int adc_oneshot_read(int, int, int* value) { *value = 1400; return read_ok ? 0 : -1; }
int adc_cali_raw_to_voltage(int, int raw, int* value) { *value = raw; return 0; }
uint32_t expander_levels = 0;
bool expander_read_ok = true;
int expander_reads = 0;
int esp_io_expander_get_level(int, uint32_t mask, uint32_t* levels) {
    ++expander_reads;
    *levels = expander_levels & mask;
    return expander_read_ok ? ESP_OK : -1;
}
''' + config + r'''
struct Board {
    int io_expander_ = 0;
    std::atomic<int> last_battery_voltage_{0}, last_battery_percentage_{-1};
    bool adc_calibrated_ = true;
    int adc1_handle_ = 0, adc1_cali_handle_ = 0;
    int64_t touch_ready_after_ = 2000000;
    bool shutting_down_ = false;
    struct TouchState {
        int raw_level = 1, stable_level = 1;
        int64_t raw_changed_us = 0, last_event_us = 0;
    };
    TouchState touch_state_[2] = {};
    std::vector<int> touch_events;
    void OnTouch(int index) { touch_events.push_back(index + 1); }
''' + functions + r'''
};
int main() {
    Board board;
    pins[TOUCH_1_GPIO] = pins[TOUCH_2_GPIO] = 1;
    auto sample = [&](int64_t time) { now_us = time; board.PollTouches(); };
    auto settle = [&]() { sample(now_us + TOUCH_DEBOUNCE_MS * 1000LL); };
    now_us = 1000000;
    pins[TOUCH_1_GPIO] = 0;
    board.PollTouches();
    settle();
    assert(board.touch_events.empty());
    sample(2100000);
    assert(board.touch_events.empty()); // 校准期间的按下保持不补触发。
    pins[TOUCH_1_GPIO] = 1;
    board.PollTouches();
    settle();
    assert(board.touch_events.empty()); // 松手不触发。
    pins[TOUCH_1_GPIO] = 0;
    board.PollTouches();
    sample(now_us + 20000);
    pins[TOUCH_1_GPIO] = 1;
    board.PollTouches();
    settle();
    assert(board.touch_events.empty()); // 短脉冲抖动不触发。
    pins[TOUCH_1_GPIO] = 0;
    board.PollTouches();
    sample(now_us + TOUCH_DEBOUNCE_MS * 1000LL - 1);
    assert(board.touch_events.empty());
    sample(now_us + 1);
    assert(board.touch_events == std::vector<int>{1});
    const int64_t first_event = now_us;
    pins[TOUCH_1_GPIO] = 1;
    board.PollTouches();
    settle();
    pins[TOUCH_1_GPIO] = 0;
    board.PollTouches();
    settle();
    assert(board.touch_events.size() == 1); // 同通道间隔内的新按下不触发。
    pins[TOUCH_1_GPIO] = 1;
    board.PollTouches();
    settle();
    sample(first_event + TOUCH_INTERVAL_MS * 1000LL);
    pins[TOUCH_1_GPIO] = pins[TOUCH_2_GPIO] = 0;
    board.PollTouches();
    settle();
    assert((board.touch_events == std::vector<int>{1, 1, 2}));
    sample(now_us + 500000);
    assert(board.touch_events.size() == 3); // 长按不重复触发。
    pins[TOUCH_1_GPIO] = 1;
    board.PollTouches();
    settle();
    board.shutting_down_ = true;
    pins[TOUCH_1_GPIO] = 0;
    board.PollTouches();
    settle();
    assert(board.touch_events.size() == 3);

    board.UpdateBatteryStatus();
    assert(board.last_battery_voltage_ == 4200 && board.last_battery_percentage_ == 100);
    read_ok = false;
    board.UpdateBatteryStatus();
    assert(board.last_battery_percentage_ == 100); // A failed sample retains the last value.
    int level = -1;
    bool charging = true, discharging = false;
    struct Case { int usb; uint32_t status; bool charging, discharging; int level; };
    const Case cases[] = {
        {0, 0, false, true, 63}, // Unpowered status pins must never imply charging/full.
        {0, IO_EXPANDER_CHARGING, false, true, 63},
        {0, IO_EXPANDER_CHARGE_DONE, false, true, 63},
        {0, IO_EXPANDER_CHARGING | IO_EXPANDER_CHARGE_DONE, false, true, 63},
        {1, 0, true, false, 63}, // Conflicting status cannot imply full.
        {1, IO_EXPANDER_CHARGING, false, false, 100}, // DONE low: full, still USB powered.
        {1, IO_EXPANDER_CHARGE_DONE, true, false, 63}, // CHRG low: charging.
        {1, IO_EXPANDER_CHARGING | IO_EXPANDER_CHARGE_DONE, false, false, 63}, // Neither asserted.
    };
    for (const auto& c : cases) {
        pins[USB_DETECT_GPIO] = c.usb;
        expander_levels = c.status;
        expander_reads = 0;
        board.last_battery_percentage_ = 63;
        assert(board.GetBatteryLevel(level, charging, discharging));
        assert(charging == c.charging && discharging == c.discharging && level == c.level);
        assert(expander_reads == c.usb); // Only read charging pins while USB powers them.
    }
    pins[USB_DETECT_GPIO] = 1;
    expander_read_ok = false;
    assert(!board.GetBatteryLevel(level, charging, discharging));
    assert(!charging && !discharging && level == 63); // Failed I2C cannot imply full/discharging.
    pins[USB_DETECT_GPIO] = 0;
    assert(board.GetBatteryLevel(level, charging, discharging));
    assert(!charging && discharging && level == 63);
    board.last_battery_percentage_ = -1;
    assert(!board.GetBatteryLevel(level, charging, discharging));
}
'''
        self.run_cpp(harness)

    def test_touch_and_shake_feedback(self):
        source = (BOARD / "ai_dual_eyed_doll_board.cc").read_text(encoding="utf-8")
        display = (BOARD / "common/dual_eye_display.cc").read_text(encoding="utf-8")
        handlers = "\n".join(method(source, signature) for signature in (
            "void PlayTouchReaction(", "static bool OnShake(", "void OnTouch("))
        player = "\n".join(method(display, signature).replace("DualEyeDisplay::", "")
                           for signature in ("bool DualEyeDisplay::ShowReaction(",
                                             "void DualEyeDisplay::CompleteAnimation("))
        self.run_cpp(r'''
#include <atomic>
#include <cassert>
#include <cstring>
#include <functional>
#include <string>
#include <string_view>
#include <vector>
#define ESP_LOGI(...) (void)0
enum DeviceState { kDeviceStateIdle, kDeviceStateConnecting,
                   kDeviceStateListening, kDeviceStateSpeaking };
struct Application {
    DeviceState state = kDeviceStateIdle;
    std::vector<std::function<void()>> tasks;
    std::vector<std::string> sounds;
    static Application& GetInstance() { static Application app; return app; }
    void Schedule(std::function<void()> task) { tasks.push_back(task); }
    DeviceState GetDeviceState() { return state; }
    void PlaySound(std::string_view sound) { sounds.emplace_back(sound); }
    void Run() { auto pending = std::move(tasks); tasks.clear();
                 for (auto& task : pending) task(); }
};
namespace BoardSounds {
constexpr std::string_view OGG_SHORT_LAUGH = "短笑声", OGG_TSUNDERE = "傲娇语音";
}
struct DualEyeDisplay {
    enum class PlaybackMode { kNormal, kPowerOn, kNetwork, kBattery, kReaction };
    bool ready_ = true, screen_enabled_ = true, lock_available = true;
    bool reaction_pending_ = false, low_battery_pending_ = false, power_on_pending_ = false;
    char reaction_emotion_[13] = {};
    PlaybackMode playback_mode_ = PlaybackMode::kNormal;
    bool Lock() { return lock_available; }
    void Unlock() {}
    const char* FindAnimation(const char* name) {
        return strcmp(name, "happy") == 0 || strcmp(name, "angry") == 0 ||
               strcmp(name, "vertigo") == 0 ? name : nullptr;
    }
    void Begin() { reaction_pending_ = false; playback_mode_ = PlaybackMode::kReaction; }
    void Finish() { CompleteAnimation(); playback_mode_ = PlaybackMode::kNormal; }
''' + player + r'''
};
struct AiDualEyedDollBoard {
    std::atomic_bool shutting_down_{false};
    DualEyeDisplay* display_ = nullptr;
''' + handlers + r'''
};
int main() {
    auto& app = Application::GetInstance();
    DualEyeDisplay display;
    AiDualEyedDollBoard board;
    board.display_ = &display;
    board.OnTouch(0);
    assert(display.reaction_emotion_[0] == '\0' && app.sounds.empty());
    app.Run();
    assert(strcmp(display.reaction_emotion_, "happy") == 0);
    assert(app.sounds == std::vector<std::string>{"短笑声"});
    board.OnTouch(1);
    assert(!board.OnShake(&board));
    app.Run();
    assert(strcmp(display.reaction_emotion_, "happy") == 0 && app.sounds.size() == 1);
    display.Begin();
    board.OnTouch(1);
    app.Run();
    assert(!board.OnShake(&board) && app.sounds.size() == 1);
    display.Finish();
    assert(display.reaction_emotion_[0] == '\0');
    board.OnTouch(1);
    app.Run();
    assert(strcmp(display.reaction_emotion_, "angry") == 0);
    assert((app.sounds == std::vector<std::string>{"短笑声", "傲娇语音"}));
    display.Begin();
    display.Finish();
    for (const auto state : {kDeviceStateConnecting, kDeviceStateListening, kDeviceStateSpeaking}) {
        app.state = state;
        board.OnTouch(0);
        app.Run();
        assert(strcmp(display.reaction_emotion_, "happy") == 0 && app.sounds.size() == 2);
        display.Begin();
        display.Finish();
        assert(board.OnShake(&board));
        assert(strcmp(display.reaction_emotion_, "vertigo") == 0 && app.sounds.size() == 2);
        display.Begin();
        display.Finish();
    }
    app.state = kDeviceStateIdle;
    assert(board.OnShake(&board));
    assert(strcmp(display.reaction_emotion_, "vertigo") == 0 && app.sounds.size() == 2);
    display.Begin();
    display.Finish();
    board.OnTouch(0);
    board.shutting_down_ = true;
    app.Run();
    board.OnTouch(1);
    assert(app.tasks.empty() && !board.OnShake(&board) && app.sounds.size() == 2);
    assert(display.reaction_emotion_[0] == '\0');
    board.shutting_down_ = false;
    board.display_ = nullptr;
    board.OnTouch(0);
    app.Run();
    assert(!board.OnShake(&board) && app.sounds.size() == 2);
    display.ready_ = false;
    assert(!display.ShowReaction("happy"));
    display.ready_ = true;
    display.screen_enabled_ = false;
    assert(!display.ShowReaction("happy"));
    display.screen_enabled_ = true;
    assert(!display.ShowReaction("不存在的动画"));
    display.lock_available = false;
    assert(!display.ShowReaction("happy"));
}
''')
