#include "dual_eye_display.h"

#include "assets.h"
#include "board.h"
#include "config.h"

#include <cstdlib>
#include <cstring>

#include <esp_heap_caps.h>
#include <esp_log.h>
#include <miniz.h>

#define TAG "DualEyeDisplay"

#define EYE_PIXELS (DISPLAY_WIDTH * DISPLAY_HEIGHT)
#define EYE_BYTES (EYE_PIXELS * sizeof(uint16_t))
#define ANIMATION_MAGIC "DEYEANIM"
#define ANIMATION_VERSION 1
#define ANIMATION_MAX_COUNT 14
#define ANIMATION_FRAME_INTERVAL_MS 40  // 仅作 fps 缺失时的兜底与开屏同步等待

// 双眼动画文件的表结构格式。
#pragma pack(push, 1)
struct AnimationFileHeader {
    char magic[8];
    uint16_t version;
    uint16_t count;
    uint32_t table_offset;
    uint32_t data_offset;
};

struct AnimationFileEntry {
    char name[12];
    uint16_t frame_count;
    uint16_t fps;
    uint32_t left_offset;
    uint32_t left_size;
    uint32_t right_offset;
    uint32_t right_size;
};
#pragma pack(pop)

static_assert(sizeof(AnimationFileHeader) == 20, "动画文件头布局不符合预期");
static_assert(sizeof(AnimationFileEntry) == 32, "动画索引布局不符合预期");

static uint32_t ReadU32(const uint8_t* data) {
    uint32_t value = 0;
    memcpy(&value, data, sizeof(value));
    return value;
}

static void* AllocateBuffer(size_t size, uint32_t caps) {
    void* buffer = heap_caps_malloc(size, caps | MALLOC_CAP_8BIT);
    if (buffer == nullptr) {
        buffer = malloc(size);
    }
    return buffer;
}

DualEyeDisplay::DualEyeDisplay(esp_lcd_panel_io_handle_t left_io,
                               esp_lcd_panel_handle_t left_panel,
                               esp_lcd_panel_io_handle_t right_io,
                               esp_lcd_panel_handle_t right_panel)
    : left_panel_(left_panel), right_panel_(right_panel) {
    width_ = DISPLAY_WIDTH;
    height_ = DISPLAY_HEIGHT;
    mutex_ = xSemaphoreCreateMutex();
    flush_done_ = xSemaphoreCreateBinary();
    frame_ = static_cast<uint16_t*>(
        heap_caps_malloc(EYE_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    if (frame_ == nullptr) {
        frame_ = static_cast<uint16_t*>(
            heap_caps_malloc(EYE_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_SPIRAM));
    }
    left_state_ = static_cast<uint8_t*>(AllocateBuffer(EYE_BYTES, MALLOC_CAP_SPIRAM));
    right_state_ = static_cast<uint8_t*>(AllocateBuffer(EYE_BYTES, MALLOC_CAP_SPIRAM));
    decode_buffer_ = static_cast<uint8_t*>(AllocateBuffer(EYE_BYTES, MALLOC_CAP_SPIRAM));
    decompressor_ = AllocateBuffer(sizeof(tinfl_decompressor), MALLOC_CAP_SPIRAM);
    if (frame_ == nullptr || left_state_ == nullptr || right_state_ == nullptr ||
        decode_buffer_ == nullptr || decompressor_ == nullptr || mutex_ == nullptr ||
        flush_done_ == nullptr || left_panel_ == nullptr || right_panel_ == nullptr) {
        ESP_LOGE(TAG, "分配动画缓冲区失败");
        return;
    }
    memset(left_state_, 0, EYE_BYTES);
    memset(right_state_, 0, EYE_BYTES);

    const esp_lcd_panel_io_callbacks_t cbs = {
        .on_color_trans_done = OnFlushDone,
    };
    if (esp_lcd_panel_io_register_event_callbacks(left_io, &cbs, this) != ESP_OK ||
        esp_lcd_panel_io_register_event_callbacks(right_io, &cbs, this) != ESP_OK) {
        ESP_LOGE(TAG, "注册双眼传输回调失败，屏幕保持关闭");
        return;
    }

    // 控制器 RAM 的上电内容不确定。即使资源分区过旧或缺失，
    // 导致动画无法加载，也要清空双眼屏幕。
    if (!DrawFrame(left_state_, left_panel_) || !DrawFrame(right_state_, right_panel_)) {
        ESP_LOGE(TAG, "清空双眼画面失败，屏幕保持关闭");
        return;
    }
    ESP_LOGI(TAG, "双眼显示关闭，显存已清空，DMA 传输完成");
    if (!LoadAnimations()) {
        ESP_LOGE(TAG, "加载双眼动画失败，请烧录本板型资源分区");
        return;
    }
    const bool has_power_on = FindAnimation("power_on") != nullptr;
    playback_mode_ = has_power_on ? PlaybackMode::kPowerOn : PlaybackMode::kNormal;
    power_on_pending_ = has_power_on;
    if (!SelectAnimation(has_power_on ? "power_on" : "calm")) {
        ESP_LOGE(TAG, "加载双眼首帧失败，请检查本板型资源分区");
        return;
    }

    if (xTaskCreate(AnimationTaskEntry, "dual_eye_anim", 4096, this, 4, &animation_task_) !=
        pdPASS) {
        ESP_LOGE(TAG, "创建双眼动画任务失败");
        animation_task_ = nullptr;
        return;
    }
    ready_ = true;
    ESP_LOGI(TAG, "双眼动画已就绪，首帧 DMA 传输完成");
}

DualEyeDisplay::~DualEyeDisplay() {
    if (animation_task_ != nullptr) {
        vTaskDelete(animation_task_);
        animation_task_ = nullptr;
    }
    // 只要已入队的 SPI 传输仍引用 DMA 缓冲区，就不能释放该缓冲区。
    if (flush_pending_) {
        (void)WaitFlush();
        flush_pending_ = false;
    }
    if (decompressor_ != nullptr) {
        heap_caps_free(decompressor_);
        decompressor_ = nullptr;
    }
    if (decode_buffer_ != nullptr) {
        heap_caps_free(decode_buffer_);
        decode_buffer_ = nullptr;
    }
    if (right_state_ != nullptr) {
        heap_caps_free(right_state_);
        right_state_ = nullptr;
    }
    if (left_state_ != nullptr) {
        heap_caps_free(left_state_);
        left_state_ = nullptr;
    }
    if (frame_ != nullptr) {
        heap_caps_free(frame_);
        frame_ = nullptr;
    }
    if (mutex_ != nullptr) {
        vSemaphoreDelete(mutex_);
        mutex_ = nullptr;
    }
    if (flush_done_ != nullptr) {
        vSemaphoreDelete(flush_done_);
        flush_done_ = nullptr;
    }
}

bool DualEyeDisplay::Lock(int timeout_ms) {
    if (mutex_ == nullptr) {
        return true;
    }
    const TickType_t timeout_ticks = timeout_ms > 0 ? pdMS_TO_TICKS(timeout_ms) : portMAX_DELAY;
    return xSemaphoreTake(mutex_, timeout_ticks) == pdTRUE;
}

void DualEyeDisplay::Unlock() {
    if (mutex_ != nullptr) {
        xSemaphoreGive(mutex_);
    }
}

bool DualEyeDisplay::OnFlushDone(esp_lcd_panel_io_handle_t, esp_lcd_panel_io_event_data_t*,
                                 void* user_ctx) {
    auto* self = static_cast<DualEyeDisplay*>(user_ctx);
    if (self == nullptr || self->flush_done_ == nullptr) {
        return false;
    }
    BaseType_t hp_task = pdFALSE;
    xSemaphoreGiveFromISR(self->flush_done_, &hp_task);
    return hp_task == pdTRUE;
}

bool DualEyeDisplay::WaitFlush() {
    return flush_done_ != nullptr &&
           xSemaphoreTake(flush_done_, pdMS_TO_TICKS(200)) == pdTRUE;
}

bool DualEyeDisplay::LoadAnimations() {
    void* data = nullptr;
    size_t size = 0;
    if (!Assets::GetInstance().GetAssetData("dual_eye.anim", data, size)) {
        ESP_LOGE(TAG, "资源分区缺少 dual_eye.anim");
        return false;
    }
    if (size < sizeof(AnimationFileHeader)) {
        ESP_LOGE(TAG, "dual_eye.anim 文件不完整");
        return false;
    }

    // 资源数据位于两个字节的魔数之后，不一定按字对齐。
    AnimationFileHeader header;
    memcpy(&header, data, sizeof(header));
    if (memcmp(header.magic, ANIMATION_MAGIC, sizeof(header.magic)) != 0 ||
        header.version != ANIMATION_VERSION || header.count == 0 ||
        header.count > ANIMATION_MAX_COUNT || header.table_offset != sizeof(header)) {
        ESP_LOGE(TAG, "双眼动画文件头无效");
        return false;
    }
    const size_t table_end =
        header.table_offset + static_cast<size_t>(header.count) * sizeof(AnimationFileEntry);
    if (table_end > size || header.data_offset < table_end || header.data_offset > size) {
        ESP_LOGE(TAG, "双眼动画索引无效");
        return false;
    }

    const auto* bytes = static_cast<const uint8_t*>(data);
    auto valid_stream = [bytes, size, &header](uint32_t offset, uint32_t length,
                                              uint16_t frame_count) {
        if (offset < header.data_offset || offset > size || length > size - offset) {
            return false;
        }
        const uint8_t* stream = bytes + offset;
        size_t cursor = 0;
        for (uint16_t frame = 0; frame < frame_count; ++frame) {
            if (length - cursor < sizeof(uint32_t)) {
                return false;
            }
            const size_t compressed_size = ReadU32(stream + cursor);
            cursor += sizeof(uint32_t);
            if (compressed_size == 0 || compressed_size > length - cursor) {
                return false;
            }
            cursor += compressed_size;
        }
        return cursor == length;
    };
    for (size_t i = 0; i < header.count; ++i) {
        AnimationFileEntry entry;
        memcpy(&entry, bytes + header.table_offset + i * sizeof(entry), sizeof(entry));
        if (entry.frame_count == 0 || entry.fps == 0 ||
            !valid_stream(entry.left_offset, entry.left_size, entry.frame_count) ||
            !valid_stream(entry.right_offset, entry.right_size, entry.frame_count)) {
            ESP_LOGE(TAG, "动画索引项 %u 无效", static_cast<unsigned>(i));
            return false;
        }
        memcpy(animations_[i].name, entry.name, sizeof(entry.name));
        animations_[i].name[sizeof(entry.name)] = '\0';
        animations_[i].frame_count = entry.frame_count;
        animations_[i].fps = entry.fps;
        animations_[i].left_stream = bytes + entry.left_offset;
        animations_[i].left_size = entry.left_size;
        animations_[i].right_stream = bytes + entry.right_offset;
        animations_[i].right_size = entry.right_size;
    }
    animation_count_ = header.count;
    return true;
}

const DualEyeAnimation* DualEyeDisplay::FindAnimation(const char* name) const {
    if (name == nullptr) return nullptr;
    for (size_t i = 0; i < animation_count_; ++i) {
        if (strcmp(animations_[i].name, name) == 0) return &animations_[i];
    }
    return nullptr;
}

bool DualEyeDisplay::StartAnimation(const char* name, PlaybackMode mode, bool restart) {
    const DualEyeAnimation* next = FindAnimation(name);
    if (next == nullptr) {
        return false;
    }
    const bool changed = restart || animation_ != next || playback_mode_ != mode;
    playback_mode_ = mode;
    if (!changed) {
        return true;
    }
    // 仅由任务选择动画：首帧由 AnimationTask 渲染，setter 不直接渲染。
    animation_ = next;
    animation_frame_ = 0;
    memset(left_state_, 0, EYE_BYTES);
    memset(right_state_, 0, EYE_BYTES);
    current_emotion_ = next->name;
    if (changed) {
        ESP_LOGI(TAG, "切换动画：%s", current_emotion_);
    }
    return true;
}

bool DualEyeDisplay::SelectAnimation(const char* emotion) {
    const char* mapped = FindAnimation(emotion) != nullptr ? emotion : MapEmotion(emotion);
    const char* previous = current_emotion_ != nullptr ? current_emotion_ : "无";
    for (size_t i = 0; i < animation_count_; ++i) {
        if (strcmp(animations_[i].name, mapped) == 0) {
            animation_ = &animations_[i];
            animation_frame_ = 0;
            memset(left_state_, 0, EYE_BYTES);
            memset(right_state_, 0, EYE_BYTES);
            if (!RenderFrame(animation_frame_)) {
                animation_ = nullptr;
                return false;
            }
            animation_frame_ = 1;
            current_emotion_ = animation_->name;
            ESP_LOGI(TAG, "切换动画：%s -> %s", previous, current_emotion_);
            return true;
        }
    }
    return false;
}

bool DualEyeDisplay::DecompressFrame(const uint8_t* compressed, size_t compressed_size,
                                     uint8_t* dest) {
    auto* decomp = static_cast<tinfl_decompressor*>(decompressor_);
    if (decomp == nullptr || compressed == nullptr || dest == nullptr) {
        return false;
    }
    tinfl_init(decomp);
    size_t src_len = compressed_size;
    size_t dest_len = EYE_BYTES;
    const tinfl_status status = tinfl_decompress(
        decomp, compressed, &src_len, dest, dest, &dest_len,
        TINFL_FLAG_PARSE_ZLIB_HEADER | TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
    return status == TINFL_STATUS_DONE && dest_len == EYE_BYTES;
}

bool DualEyeDisplay::RenderEyeFrame(const uint8_t* stream, size_t stream_size,
                                    uint16_t frame_index, uint8_t* state) {
    const uint8_t* cursor = stream;
    const uint8_t* end = stream + stream_size;
    for (uint16_t i = 0; i <= frame_index; ++i) {
        if (cursor + sizeof(uint32_t) > end) {
            return false;
        }
        const uint32_t compressed_size = ReadU32(cursor);
        cursor += sizeof(uint32_t);
        if (compressed_size > static_cast<size_t>(end - cursor)) {
            return false;
        }
        if (i == frame_index) {
            if (!DecompressFrame(cursor, compressed_size, decode_buffer_)) {
                ESP_LOGE(TAG, "解压动画帧 %u 失败", static_cast<unsigned>(frame_index));
                return false;
            }
            for (size_t byte = 0; byte < EYE_BYTES; ++byte) {
                state[byte] ^= decode_buffer_[byte];
            }
            return true;
        }
        cursor += compressed_size;
    }
    return false;
}

bool DualEyeDisplay::DrawFrame(const uint8_t* state, esp_lcd_panel_handle_t panel) {
    if (state == nullptr || panel == nullptr || frame_ == nullptr) {
        return false;
    }
    // 超时的 SPI 传输仍可能占用共享 DMA 缓冲区。
    // 必须确认传输完成后，才能替换任何像素数据。
    if (flush_pending_) {
        if (!WaitFlush()) {
            ESP_LOGW(TAG, "上一帧双眼传输尚未完成");
            return false;
        }
        flush_pending_ = false;
    }
    // 动画文件以小端序存储 RGB565；屏幕要求先发送高字节。
    for (size_t pixel = 0; pixel < EYE_PIXELS; ++pixel) {
        frame_[pixel] = static_cast<uint16_t>((state[pixel * 2] << 8) | state[pixel * 2 + 1]);
    }
    xSemaphoreTake(flush_done_, 0);
    const auto error =
        esp_lcd_panel_draw_bitmap(panel, 0, 0, DISPLAY_WIDTH, DISPLAY_HEIGHT, frame_);
    if (error != ESP_OK) {
        ESP_LOGE(TAG, "绘制眼屏画面失败：%s", esp_err_to_name(error));
        return false;
    }
    flush_pending_ = true;
    if (!WaitFlush()) {
        ESP_LOGW(TAG, "眼屏传输超时");
        return false;
    }
    flush_pending_ = false;
    return true;
}

bool DualEyeDisplay::RenderFrame(uint16_t frame_index) {
    if (animation_ == nullptr || frame_index >= animation_->frame_count) {
        return false;
    }
    if (!RenderEyeFrame(animation_->left_stream, animation_->left_size, frame_index, left_state_)) {
        return false;
    }
    if (animation_->right_stream == animation_->left_stream &&
        animation_->right_size == animation_->left_size) {
        memcpy(right_state_, left_state_, EYE_BYTES);
    } else if (!RenderEyeFrame(animation_->right_stream, animation_->right_size, frame_index,
                               right_state_)) {
        return false;
    }
    return DrawFrame(left_state_, left_panel_) && DrawFrame(right_state_, right_panel_);
}

void DualEyeDisplay::AnimationTaskEntry(void* arg) {
    static_cast<DualEyeDisplay*>(arg)->AnimationTask();
}

TickType_t DualEyeDisplay::FrameInterval() const {
    // 资源包自带 fps（历史包统一 25）。旧代码固定 40 ms，把 fps 字段白白浪费了。
    const uint16_t fps = (animation_ != nullptr && animation_->fps != 0) ? animation_->fps : 25;
    uint32_t interval_ms = 1000u / fps;
    const uint8_t percent = frame_rate_percent_.load(std::memory_order_relaxed);
    if (percent > 0 && percent < 100) {
        interval_ms = interval_ms * 100u / percent;
    }
    // 资源异常时不至于把任务拖成狂刷或长睡。
    if (interval_ms < 20) interval_ms = 20;
    if (interval_ms > 200) interval_ms = 200;
    return pdMS_TO_TICKS(interval_ms);
}

void DualEyeDisplay::AnimationTask() {
    TickType_t last_frame_start = xTaskGetTickCount();
    TickType_t deadline_base = last_frame_start;
    TickType_t frame_interval = pdMS_TO_TICKS(ANIMATION_FRAME_INTERVAL_MS);
    while (true) {
        // 熄屏期间不渲染也不空转：阻塞到 SetScreenEnabled() 通知，
        // 500 ms 仅作通知丢失时的兜底，正常路径不会周期性唤醒。
        if (!screen_enabled_.load(std::memory_order_acquire)) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
            deadline_base = xTaskGetTickCount();
            last_frame_start = deadline_base;
            continue;
        }
        // 帧间隔取决于当前动画，必须在锁内取，避免与切换动画竞态。
        if (!Lock(20)) {
            vTaskDelay(pdMS_TO_TICKS(ANIMATION_FRAME_INTERVAL_MS));
            deadline_base = xTaskGetTickCount();
            continue;
        }
        const TickType_t tick_interval = FrameInterval();
        Unlock();

        // 目标是帧起始时间间隔等于 tick_interval，并计入解码和 DMA 耗时。
        // 超时后重新计算基准，不立即补发积压帧。
        vTaskDelayUntil(&deadline_base, tick_interval);
        if (!Lock(20)) {
            deadline_base = xTaskGetTickCount();
            continue;
        }
        const TickType_t iteration_start = xTaskGetTickCount();
        deadline_base = iteration_start;
        if (screen_enabled_.load(std::memory_order_relaxed) && animation_ != nullptr) {
            const bool frame_due = static_cast<TickType_t>(xTaskGetTickCount() -
                                                          last_frame_start) >= frame_interval;
            // 被打断的开机动画保持待播放状态，并从第 0 帧重新开始。
            // 最后一帧的起始间隔结束后，才标记动画完成。
            if (frame_due && animation_frame_ >= animation_->frame_count) {
                CompleteAnimation();
                animation_frame_ = 0;
                memset(left_state_, 0, EYE_BYTES);
                memset(right_state_, 0, EYE_BYTES);
            }
            // 即使低电量帧的保持时间更长，也要每个 tick 轮询一次状态。
            UpdatePlayback();
            if (animation_ != nullptr && (animation_frame_ == 0 || frame_due)) {
                const TickType_t frame_start = xTaskGetTickCount();
                if (RenderFrame(animation_frame_)) {
                    ++animation_frame_;
                    last_frame_start = frame_start;
                    // 动画可能在本帧渲染期间切换，按新动画重算下一帧间隔。
                    frame_interval = FrameInterval();
                    if (playback_mode_ == PlaybackMode::kBattery) {
                        const TickType_t battery_interval =
                            pdMS_TO_TICKS(3000) / animation_->frame_count;
                        if (battery_interval > frame_interval) {
                            frame_interval = battery_interval;
                        }
                    }
                } else {
                    // 解码或传输失败后，不要重试 XOR 差分帧。
                    ESP_LOGE(TAG, "动画帧处理失败，停止播放");
                    animation_ = nullptr;
                    current_emotion_ = nullptr;
                }
            }
        }
        Unlock();
        const TickType_t iteration_done = xTaskGetTickCount();
        if (static_cast<TickType_t>(iteration_done - iteration_start) >= tick_interval) {
            // 慢帧会降低实际 FPS。重新设置截止时间，不要立即连续渲染多帧来偿还调度欠账。
            deadline_base = iteration_done;
        }
    }
}

void DualEyeDisplay::UpdatePlayback() {
    if (reaction_emotion_[0] != '\0') {
        if (StartAnimation(reaction_emotion_, PlaybackMode::kReaction, reaction_pending_)) {
            reaction_pending_ = false;
            return;
        }
        reaction_emotion_[0] = '\0';
        reaction_pending_ = false;
    }
    if (low_battery_pending_) {
        if (StartAnimation("battery", PlaybackMode::kBattery)) {
            return;
        }
        low_battery_pending_ = false;  // 旧的八动画资源包没有低电量提示。
    }
    if (power_on_pending_) {
        if (StartAnimation("power_on", PlaybackMode::kPowerOn)) {
            return;
        }
        power_on_pending_ = false;
    }
    if (setup_mode_active_) {
        if (StartAnimation(network_is_wifi_ ? "network_wifi" : "network4g",
                           PlaybackMode::kNetwork)) {
            return;
        }
    }
    StartAnimation(requested_emotion_, PlaybackMode::kNormal);
}

void DualEyeDisplay::CompleteAnimation() {
    switch (playback_mode_) {
    case PlaybackMode::kBattery:
        low_battery_pending_ = false;
        break;
    case PlaybackMode::kPowerOn:
        power_on_pending_ = false;
        break;
    case PlaybackMode::kReaction:
        if (!reaction_pending_) reaction_emotion_[0] = '\0';
        break;
    default:
        break;
    }
    // 这里不执行绘制：AnimationTask 在边界处重置差分状态，
    // 然后由 UpdatePlayback 直接选择当前优先级最高的状态。
}

const char* DualEyeDisplay::MapEmotion(const char* emotion) {
    if (emotion == nullptr || emotion[0] == '\0') {
        return "calm";
    }
    if (strcmp(emotion, "happy") == 0 || strcmp(emotion, "laughing") == 0 ||
        strcmp(emotion, "funny") == 0 || strcmp(emotion, "confident") == 0 ||
        strcmp(emotion, "relaxed") == 0 || strcmp(emotion, "delicious") == 0 ||
        strcmp(emotion, "cool") == 0 || strcmp(emotion, "silly") == 0) {
        return "happy";
    }
    if (strcmp(emotion, "sad") == 0 || strcmp(emotion, "crying") == 0) {
        return "sad";
    }
    if (strcmp(emotion, "angry") == 0) {
        return "angry";
    }
    if (strcmp(emotion, "surprised") == 0) {
        return "surprised";
    }
    if (strcmp(emotion, "vertigo") == 0 || strcmp(emotion, "shocked") == 0 ||
        strcmp(emotion, "thinking") == 0 || strcmp(emotion, "confused") == 0) {
        return "vertigo";
    }
    if (strcmp(emotion, "sleepy") == 0) {
        return "sleepy";
    }
    if (strcmp(emotion, "shy") == 0 || strcmp(emotion, "embarrassed") == 0) {
        return "shy";
    }
    if (strcmp(emotion, "calm") == 0 || strcmp(emotion, "cute") == 0 ||
        strcmp(emotion, "loving") == 0 || strcmp(emotion, "kissy") == 0 ||
        strcmp(emotion, "winking") == 0 || strcmp(emotion, "neutral") == 0 ||
        strcmp(emotion, "robot_2") == 0) {
        return "calm";
    }
    return "calm";
}

void DualEyeDisplay::SetNormalEmotion(const char* emotion) {
    const char* mapped = MapEmotion(emotion);
    strncpy(requested_emotion_, mapped, sizeof(requested_emotion_) - 1);
    requested_emotion_[sizeof(requested_emotion_) - 1] = '\0';
}

bool DualEyeDisplay::SetEmotion(const char* emotion) {
    if (!Lock()) {
        return false;
    }
    SetNormalEmotion(emotion);
    Unlock();
    return ready_;
}

void DualEyeDisplay::SetSetupMode(bool active, bool is_wifi) {
    if (!Lock()) {
        return;
    }
    network_is_wifi_ = is_wifi;
    setup_mode_active_ = active;
    Unlock();
}

bool DualEyeDisplay::ShowReaction(const char* emotion) {
    if (!Lock()) return false;
    // 一轮反应完成前拒绝新请求，避免重复触摸打断动画或堆积提示音。
    const bool accepted = ready_ && screen_enabled_.load(std::memory_order_relaxed) &&
                          FindAnimation(emotion) != nullptr &&
                          playback_mode_ != PlaybackMode::kReaction && !reaction_pending_ &&
                          reaction_emotion_[0] == '\0';
    if (accepted) {
        strncpy(reaction_emotion_, emotion, sizeof(reaction_emotion_) - 1);
        reaction_emotion_[sizeof(reaction_emotion_) - 1] = '\0';
        reaction_pending_ = true;
    }
    Unlock();
    return accepted;
}

void DualEyeDisplay::NotifyLowBattery() {
    if (!Lock()) {
        return;
    }
    // 多次通知会合并处理；已经播放中的低电量动画不会重新开始。
    low_battery_pending_ = true;
    Unlock();
}

void DualEyeDisplay::UpdateStatusBar(bool update_all) {
    // 与 LVGL 保持一致：启动或完整刷新时不检测低电量边沿。
    if (update_all) {
        return;
    }
    int level = 0;
    bool charging = false;
    bool discharging = false;
    // 主板采样可能获取其他锁或执行 IO，此处不要持有显示锁。
    if (!Board::GetInstance().GetBatteryLevel(level, charging, discharging)) {
        return;
    }
    if (!Lock()) {
        return;
    }
    // LVGL 仅在未充电且电量 <= 0 时选择空电量图标。
    const bool low = !charging && level <= 0 && discharging;
    if (low && !low_battery_active_) {
        low_battery_pending_ = true;
    } else if (!low) {
        // 下一次动画 tick 会重新计算优先级。
        low_battery_pending_ = false;
    }
    low_battery_active_ = low;
    Unlock();
}

void DualEyeDisplay::SetStatus(const char* status) { ESP_LOGD(TAG, "状态：%s", status); }

void DualEyeDisplay::SetChatMessage(const char* role, const char* content) {
    ESP_LOGD(TAG, "对话 %s：%s", role, content);
}

void DualEyeDisplay::ShowNotification(const char* notification, int duration_ms) {
    ESP_LOGD(TAG, "通知（%d 毫秒）：%s", duration_ms, notification);
}

bool DualEyeDisplay::SetScreenEnabled(bool enabled) {
    DisplayLockGuard lock(this);
    if (enabled && !ready_) {
        ESP_LOGE(TAG, "首帧尚未就绪，屏幕保持关闭");
        return false;
    }
    if (left_panel_ == nullptr || right_panel_ == nullptr) {
        return false;
    }
    // 在两个屏幕的开启显示命令均成功前，保持动画任务暂停。
    screen_enabled_.store(false, std::memory_order_release);
    const auto left_error = esp_lcd_panel_disp_on_off(left_panel_, enabled);
    const auto right_error = esp_lcd_panel_disp_on_off(right_panel_, enabled);
    if (left_error != ESP_OK || right_error != ESP_OK) {
        esp_lcd_panel_disp_on_off(left_panel_, false);
        esp_lcd_panel_disp_on_off(right_panel_, false);
        ESP_LOGE(TAG, "%s双眼屏失败：左眼=%s，右眼=%s；屏幕保持关闭", enabled ? "开启" : "关闭",
                 esp_err_to_name(left_error), esp_err_to_name(right_error));
        return false;
    }
    if (enabled) {
        // 熄屏期间动画不再刷新，GRAM 与差分状态都已过期。
        // 清零后从当前动画首帧整帧重绘，避免唤醒瞬间闪出旧画面。
        memset(left_state_, 0, EYE_BYTES);
        memset(right_state_, 0, EYE_BYTES);
        animation_frame_ = 0;
        bool first_frame_ready = false;
        if (animation_ != nullptr) {
            first_frame_ready = RenderFrame(0);
            if (first_frame_ready) {
                animation_frame_ = 1;
            } else {
                ESP_LOGW(TAG, "唤醒首帧渲染失败，交给动画任务重试");
            }
        }
        // 渲染成功说明像素已进 GRAM，只需等控制器扫完一帧；失败则保守等待。
        vTaskDelay(pdMS_TO_TICKS(first_frame_ready ? 10 : ANIMATION_FRAME_INTERVAL_MS));
        screen_enabled_.store(true, std::memory_order_release);
        ESP_LOGI(TAG, "双眼首帧已完成，显示已开启");
    } else {
        ESP_LOGI(TAG, "双眼显示已关闭，动画任务转入等待");
    }
    // 开屏立即出画，关屏立即停摆：两种情况都叫醒动画任务。
    if (animation_task_ != nullptr) {
        xTaskNotifyGive(animation_task_);
    }
    return true;
}

void DualEyeDisplay::SetPowerSaveMode(bool on) {
    // 省电档统一走 60% 帧率；正常档回到资源自身 fps。
    // 关屏时动画任务本就停摆，这个系数是为"只降帧不关屏"的档位预留的，
    // 一旦后续把省电策略改成调暗背光而非熄屏，这里无需再改显示层。
    frame_rate_percent_.store(on ? 60 : 100, std::memory_order_relaxed);
    SetScreenEnabled(!on);
}
