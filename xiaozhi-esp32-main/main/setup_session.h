#pragma once

#include <cstdint>

// 由主任务持有。异步结果携带请求发起前记录的会话编号。
class SetupSession {
public:
    static constexpr int64_t kTimeoutUs = 180 * 1000000LL;

    uint32_t Start(int64_t now_us) {
        if (IsActive())
            return active_id_;
        if (++generation_ == 0)
            ++generation_;
        active_id_ = generation_;
        deadline_us_ = now_us + kTimeoutUs;
        saw_pending_activation_ = false;
        wifi_provisioned_ = false;
        wifi_provisioned_us_ = 0;
        last_query_started_us_ = now_us;
        return active_id_;
    }

    void Stop() {
        active_id_ = 0;
        saw_pending_activation_ = false;
        wifi_provisioned_ = false;
        wifi_provisioned_us_ = 0;
    }

    uint32_t Id() const { return active_id_; }
    bool IsActive() const { return active_id_ != 0; }
    bool HasExpired(int64_t now_us) const { return IsActive() && now_us >= deadline_us_; }

    void ObserveWifiProvisioned(uint32_t id, int64_t now_us) {
        if (id == 0 || id != active_id_ || HasExpired(now_us))
            return;
        wifi_provisioned_ = true;
        wifi_provisioned_us_ = now_us;
    }

    bool ObserveActivation(uint32_t id, bool pending, int64_t now_us, int64_t query_started_us) {
        if (id == 0 || id != active_id_ || HasExpired(now_us) ||
            query_started_us < last_query_started_us_)
            return false;
        last_query_started_us_ = query_started_us;
        if (pending)
            saw_pending_activation_ = true;
        // 离线配网可能错过 pending；只接受本次配网成功后发起的云端确认。
        // 已绑定设备仅重新进入会话，或配网前的旧查询，都不能据此退出。
        return !pending && (saw_pending_activation_ ||
                            (wifi_provisioned_ && query_started_us >= wifi_provisioned_us_));
    }

private:
    uint32_t generation_ = 0;
    uint32_t active_id_ = 0;
    int64_t deadline_us_ = 0;
    bool saw_pending_activation_ = false;
    bool wifi_provisioned_ = false;
    int64_t wifi_provisioned_us_ = 0;
    int64_t last_query_started_us_ = 0;
};
