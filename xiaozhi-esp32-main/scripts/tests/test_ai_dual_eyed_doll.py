"""Exercise the board's toggle touch inputs and USB-gated charger status."""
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
#define ESP_LOGI(tag, format, index, level) touch_events.push_back(index)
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
    int64_t touch_last_us_[2] = {};
    int touch_level_[2] = {};
    std::vector<int> touch_events;
''' + functions + r'''
};
int main() {
    Board board;
    now_us = 1000000;
    pins[TOUCH_1_GPIO] = 1;
    board.PollTouches();
    assert(board.touch_events.empty()); // Ignore calibration changes and retain baseline.
    now_us = 2100000;
    board.PollTouches();
    assert(board.touch_events.empty());
    pins[TOUCH_1_GPIO] = 0;
    board.PollTouches(); // Falling edge is also a new touch in toggle mode.
    assert(board.touch_events == std::vector<int>{1});
    now_us += 20000;
    pins[TOUCH_1_GPIO] = 1;
    board.PollTouches();
    now_us += 20000;
    pins[TOUCH_1_GPIO] = 0;
    board.PollTouches();
    assert(board.touch_events.size() == 1); // Suppress short-interval bounce.
    now_us += 220000;
    pins[TOUCH_1_GPIO] = 1;
    pins[TOUCH_2_GPIO] = 1;
    board.PollTouches();
    assert((board.touch_events == std::vector<int>{1, 1, 2}));
    now_us += 500000;
    board.PollTouches();
    assert(board.touch_events.size() == 3); // A latched level does not retrigger.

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
        with tempfile.TemporaryDirectory() as tmp:
            cpp = pathlib.Path(tmp) / "doll-inputs.cc"
            binary = pathlib.Path(tmp) / "doll-inputs.exe"
            cpp.write_text(harness, encoding="utf-8")
            compiler = pathlib.Path(shutil.which("c++"))
            command = [str(compiler), "-std=c++17", str(cpp), "-o", str(binary)]
            env = os.environ.copy()
            if os.name == "nt":
                # MinGW helper tools and runtime DLLs may live outside the test directory.
                env["COMPILER_PATH"] = str(compiler.parent)
                command.append("-static")
            subprocess.run(command, env=env, check=True, timeout=30)
            subprocess.run([str(binary)], check=True, timeout=30)
