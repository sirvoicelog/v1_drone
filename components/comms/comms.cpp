#include "comms.hpp"

#include <array>
#include <atomic>
#include <cstring>

#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

#include "config.hpp"

// The one file that sees both protocol and the ESP-NOW SDK, so the link-limit
// checks live here.
static_assert(cmd::kLinkMaxPayload == ESP_NOW_MAX_DATA_LEN, "protocol payload limit mismatch");
static_assert(sendq::kMaxData      == ESP_NOW_MAX_DATA_LEN, "send_queue payload mismatch");
static_assert(sendq::kMacLen       == ESP_NOW_ETH_ALEN,     "send_queue MAC length mismatch");
static_assert(cmd::kMacLen         == ESP_NOW_ETH_ALEN,     "protocol MAC length mismatch");

namespace comms {
namespace {   // private to this file

constexpr const char *TAG = "comms";

std::atomic<uint32_t> g_tx_counter[cmd::kNumCmds] = {};

const char *prio_name(sendq::Priority p)
{
    switch (p) {
    case sendq::Priority::Low:      return "LOW";
    case sendq::Priority::Normal:   return "NORMAL";
    case sendq::Priority::High:     return "HIGH";
    case sendq::Priority::Critical: return "CRITICAL";
    }
    return "?";
}

class EspNowNode {
public:
    EspNowNode() : queue_(cfg::kTxQueueCapacity) {}   // no FreeRTOS/Wi-Fi calls here

    void start()
    {
        self_ = this;
        tx_done_ = xSemaphoreCreateBinary();
        configASSERT(tx_done_ != nullptr);

        rx_queue_ = xQueueCreate(cfg::kRxQueueLen, sizeof(cmd::Message));
        configASSERT(rx_queue_ != nullptr);

        init_nvs();
        init_wifi();
        init_espnow();

        xTaskCreatePinnedToCore(&EspNowNode::sender_task, "espnow_tx", cfg::kStackDefault,
                                this, cfg::kCommsTxPrio, &sender_, cfg::kSensorCore);
    }

    // Non-blocking. Safe to call from any task (not from an ISR).
    // This is the ONE choke point every outgoing packet passes through, so the
    // "no broadcast" rule cannot be bypassed by any caller.
    sendq::PushResult send(const cmd::Mac &dest, const void *data, size_t len,
                           sendq::Priority prio, uint8_t retries)
    {
        if (!cmd::is_unicast(dest) || data == nullptr || len == 0 ||
            len > sendq::kMaxData || sender_ == nullptr) {
            ++c_tx_rejected_;
            if (log_ok(kLogReject)) ESP_LOGW(TAG, "send refused: bad destination/argument, or start() not called");
            return sendq::PushResult::Invalid;
        }
        sendq::Message m;
        m.dest     = dest;
        std::memcpy(m.data.data(), data, len);
        m.len      = static_cast<uint8_t>(len);
        m.priority = prio;
        m.retries  = retries;

        const sendq::PushResult r = queue_.push(m);
        if (r == sendq::PushResult::Ok || r == sendq::PushResult::OkEvicted) {
            if (r == sendq::PushResult::OkEvicted && log_ok(kLogEvict)) {
                ESP_LOGW(TAG, "TX queue full: evicted a lower-priority message");
            }
            xTaskNotifyGive(sender_);   // wake the sender
        } else {
            ++c_tx_rejected_;
            if (log_ok(kLogReject)) {
                ESP_LOGW(TAG, "enqueue rejected (%s)", r == sendq::PushResult::Full ? "queue full" : "no memory");
            }
        }
        return r;
    }

    QueueHandle_t rx_queue() const { return rx_queue_; }
    bool cut_requested() const { return cut_flag_.load(std::memory_order_acquire); }
    void clear_cut()           { cut_flag_.store(false, std::memory_order_release); }
    const cmd::Mac &own_mac() const { return own_mac_; }

    void get_stats(Stats &s) const
    {
        s.rx_ok              = c_rx_ok_.load(std::memory_order_relaxed);
        s.rx_bad_packet      = c_rx_bad_packet_.load(std::memory_order_relaxed);
        s.rx_not_for_me      = c_rx_not_for_me_.load(std::memory_order_relaxed);
        s.rx_wrong_direction = c_rx_wrong_direction_.load(std::memory_order_relaxed);
        s.rx_unpaired        = c_rx_unpaired_.load(std::memory_order_relaxed);
        s.rx_stale           = c_rx_stale_.load(std::memory_order_relaxed);
        s.rx_peer_table_full = c_rx_peer_table_full_.load(std::memory_order_relaxed);
        s.rx_queue_full      = c_rx_queue_full_.load(std::memory_order_relaxed);
        s.tx_ok              = c_tx_ok_.load(std::memory_order_relaxed);
        s.tx_failed          = c_tx_failed_.load(std::memory_order_relaxed);
        s.tx_rejected        = c_tx_rejected_.load(std::memory_order_relaxed);
    }

private:
    // ---- Receive side: runs in the Wi-Fi task, keep it tiny ----

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
    static void on_send(const esp_now_send_info_t *, esp_now_send_status_t status)
#else
    static void on_send(const uint8_t *, esp_now_send_status_t status)
#endif
    {
        self_->tx_ok_ = (status == ESP_NOW_SEND_SUCCESS);
        xSemaphoreGive(self_->tx_done_);
    }

    static bool accepts(cmd::Cmd c)
    {
        return cfg::kIsDrone ? cmd::for_drone(c) : cmd::for_controller(c);
    }

    static bool is_paired(const uint8_t *src)
    {
        return cfg::kAcceptAnySource || std::memcmp(src, cfg::kPeerMac.data(), cmd::kMacLen) == 0;
    }

    static bool is_cut(const cmd::Header &h)
    {
        return h.cmd == cmd::Cmd::Motion &&
               h.sub == static_cast<uint8_t>(cmd::MotionType::Cut);
    }

    // Per-sender replay/stale state. Counters are only comparable within ONE sender's
    // stream, so each sender gets its own entry (a groundstation hears many drones).
    struct RxPeer {
        bool     used = false;
        cmd::Mac mac{};
        bool     have[cmd::kNumCmds] = {};
        uint32_t last[cmd::kNumCmds] = {};
        int64_t  last_accept_us = 0;
    };

    // Existing entry for `src`, or a new one. When the table is full, only a sender
    // that has gone quiet (past the resync window) gives up its slot, so a flood of
    // spoofed MACs cannot push out an active peer. nullptr = no room.
    RxPeer *find_peer(const uint8_t *src, int64_t now)
    {
        RxPeer *free_slot = nullptr, *stalest = nullptr;
        for (RxPeer &p : rx_peers_) {
            if (!p.used) { if (!free_slot) free_slot = &p; continue; }
            if (std::memcmp(p.mac.data(), src, cmd::kMacLen) == 0) return &p;
            if (!stalest || p.last_accept_us < stalest->last_accept_us) stalest = &p;
        }
        RxPeer *slot = free_slot;
        if (!slot && stalest && now - stalest->last_accept_us > resync_us()) slot = stalest;
        if (!slot) return nullptr;
        *slot = RxPeer{};
        slot->used = true;
        std::memcpy(slot->mac.data(), src, cmd::kMacLen);
        return slot;
    }

    static constexpr int64_t resync_us() { return static_cast<int64_t>(cfg::kLinkResyncMs) * 1000; }

    enum class Fresh { Yes, Stale, TableFull };

    // Wrap-safe "newer than last seen" per sender and command type. Wi-Fi task only.
    //
    // If nothing has been accepted from a sender for kLinkResyncMs, it most likely
    // rebooted and restarted its counters from 1. Forget its old ones, or every
    // packet from the new session would look stale and be dropped forever.
    Fresh fresh(const cmd::Header &h, const uint8_t *src)
    {
        if (is_cut(h)) return Fresh::Yes;   // never drop an emergency stop
        const size_t i = static_cast<uint8_t>(h.cmd);
        if (i >= cmd::kNumCmds) return Fresh::Stale;

        const int64_t now = esp_timer_get_time();
        RxPeer *p = find_peer(src, now);
        if (!p) return Fresh::TableFull;

        if (now - p->last_accept_us > resync_us()) {
            std::memset(p->have, 0, sizeof(p->have));
        }
        if (p->have[i] && static_cast<int32_t>(h.counter - p->last[i]) <= 0) return Fresh::Stale;

        p->have[i]        = true;
        p->last[i]        = h.counter;
        p->last_accept_us = now;
        return Fresh::Yes;
    }

    static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
    {
        EspNowNode *s = self_;
        if (info == nullptr || info->src_addr == nullptr) return;   // cannot attribute it

        // Only frames addressed to THIS device. A broadcast, or a frame for anyone else,
        // is ignored: the radio normally filters other unicast, but a broadcast reaches
        // every device in range, and a command must never act on one.
        if (info->des_addr == nullptr ||
            std::memcmp(info->des_addr, s->own_mac_.data(), cmd::kMacLen) != 0) {
            ++s->c_rx_not_for_me_;
            return;
        }

        cmd::Message m;
        std::memcpy(m.src.data(), info->src_addr, cmd::kMacLen);
        // A sender is one device. A group (multicast/broadcast) or all-zero source is malformed,
        // and would leave Message::src useless as the address to reply to.
        if (!cmd::is_unicast(m.src))   { ++s->c_rx_bad_packet_;      return; }
        if (!cmd::parse(data, len, m)) { ++s->c_rx_bad_packet_;      return; }   // version / cmd / sub / length
        if (!accepts(m.h.cmd))         { ++s->c_rx_wrong_direction_; return; }   // wrong direction for this role
        if (!is_paired(info->src_addr)) { ++s->c_rx_unpaired_;       return; }   // not our controller

        switch (s->fresh(m.h, info->src_addr)) {
        case Fresh::Yes:       break;
        case Fresh::Stale:     ++s->c_rx_stale_;           return;   // stale or duplicate
        case Fresh::TableFull: ++s->c_rx_peer_table_full_; return;
        }

        m.rx_us = esp_timer_get_time();
        std::memcpy(m.src.data(), info->src_addr, cmd::kMacLen);   // parse() does not touch src; stamp it

        if (is_cut(m.h)) {
            s->cut_flag_.store(true, std::memory_order_release);   // fast path
        }
        if (xQueueSend(s->rx_queue_, &m, 0) == pdTRUE) {           // never block the Wi-Fi task
            ++s->c_rx_ok_;
        } else {
            ++s->c_rx_queue_full_;
        }
    }

    // ---- Sender task: the only place that calls esp_now_send() ----

    static void sender_task(void *arg)
    {
        auto *self = static_cast<EspNowNode *>(arg);
        for (;;) {
            sendq::Message m;
            if (!self->queue_.pop(m)) {
                ulTaskNotifyTake(pdTRUE, portMAX_DELAY);   // sleep until enqueue
                continue;
            }
            self->transmit(m);
        }
    }

    // ESP-NOW only sends to registered peers and holds at most ESP_NOW_MAX_TOTAL_PEER_NUM
    // (20) of them. A groundstation can talk to more drones than that, so keep a small
    // least-recently-used table: register on first use, and when the table is full drop the
    // peer that has been idle longest. Sender task only.
    struct TxPeer {
        bool     used = false;
        cmd::Mac mac{};
        uint32_t used_at = 0;
    };

    bool ensure_peer(const cmd::Mac &mac)
    {
        ++tx_clock_;
        TxPeer *free_slot = nullptr, *oldest = nullptr;
        for (TxPeer &p : tx_peers_) {
            if (p.used && p.mac == mac) { p.used_at = tx_clock_; return true; }
            if (!p.used) { if (!free_slot) free_slot = &p; }
            else if (!oldest || p.used_at < oldest->used_at) oldest = &p;
        }

        TxPeer *slot = free_slot ? free_slot : oldest;
        if (slot->used) {
            esp_now_del_peer(slot->mac.data());
            slot->used = false;
        }

        esp_now_peer_info_t peer = {};
        std::memcpy(peer.peer_addr, mac.data(), ESP_NOW_ETH_ALEN);
        peer.channel = 0;   // current channel
        peer.ifidx   = WIFI_IF_STA;
        peer.encrypt = false;
        esp_err_t e = esp_now_add_peer(&peer);
        if (e == ESP_ERR_ESPNOW_EXIST) e = ESP_OK;   // already registered elsewhere: fine
        if (e != ESP_OK) {
            ESP_LOGE(TAG, "add_peer failed: %s, dropping", esp_err_to_name(e));
            return false;
        }
        slot->mac = mac;
        slot->used = true;
        slot->used_at = tx_clock_;
        return true;
    }

    void transmit(const sendq::Message &m)
    {
        if (!ensure_peer(m.dest)) {
            ++c_tx_failed_;
            return;
        }

        const TickType_t tx_timeout = pdMS_TO_TICKS(cfg::kTxTimeoutMs);
        bool delivered = false;
        for (uint8_t attempt = 0; attempt <= m.retries && !delivered; ++attempt) {
            xSemaphoreTake(tx_done_, 0);   // clear any stale signal
            tx_ok_ = false;

            const esp_err_t err = esp_now_send(m.dest.data(), m.data.data(), m.len);
            if (err != ESP_OK) {
                if (log_ok(kLogDrop)) ESP_LOGW(TAG, "esp_now_send: %s", esp_err_to_name(err));
                vTaskDelay(pdMS_TO_TICKS(10));   // e.g. internal buffers full
                continue;
            }
            if (xSemaphoreTake(tx_done_, tx_timeout) == pdTRUE) {
                delivered = tx_ok_;
            }
        }

        if (delivered) {
            ++c_tx_ok_;
            ESP_LOGD(TAG, "[%s] sent, %u left in queue", prio_name(m.priority),
                     static_cast<unsigned>(queue_.size()));
        } else {
            // A unicast to an absent peer fails every time, so this must not log per packet.
            ++c_tx_failed_;
            if (log_ok(kLogDrop)) {
                ESP_LOGW(TAG, "[%s] to " MACSTR " DROPPED after retries (no ACK?), %u left in queue",
                         prio_name(m.priority), MAC2STR(m.dest), static_cast<unsigned>(queue_.size()));
            }
        }
    }

    // ---- Init ----

    static void init_nvs()
    {
        esp_err_t ret = nvs_flash_init();
        if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
            ESP_ERROR_CHECK(nvs_flash_erase());
            ret = nvs_flash_init();
        }
        ESP_ERROR_CHECK(ret);
    }

    static void init_wifi()
    {
        ESP_ERROR_CHECK(esp_netif_init());
        ESP_ERROR_CHECK(esp_event_loop_create_default());

        wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();   // not "cfg": that's our namespace
        ESP_ERROR_CHECK(esp_wifi_init(&wcfg));
        ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_start());
        ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));          // no modem sleep: lower rx latency
        ESP_ERROR_CHECK(esp_wifi_set_channel(cfg::kChannel, WIFI_SECOND_CHAN_NONE));

        ESP_ERROR_CHECK(esp_read_mac(self_->own_mac_.data(), ESP_MAC_WIFI_STA));
        ESP_LOGI(TAG, "my STA MAC: " MACSTR, MAC2STR(self_->own_mac_));
    }

    static void init_espnow()
    {
        ESP_ERROR_CHECK(esp_now_init());
        ESP_ERROR_CHECK(esp_now_register_send_cb(&EspNowNode::on_send));
        ESP_ERROR_CHECK(esp_now_register_recv_cb(&EspNowNode::on_recv));
    }

    // At most one warning per second per category, whatever the packet rate.
    enum LogKind { kLogEvict, kLogReject, kLogDrop, kLogKinds };
    bool log_ok(LogKind k)
    {
        const int64_t now = esp_timer_get_time();
        const int64_t last = last_log_us_[k].load(std::memory_order_relaxed);
        if (last != 0 && now - last < 1'000'000) return false;
        last_log_us_[k].store(now, std::memory_order_relaxed);
        return true;
    }

    // ---- State ----

    sendq::SendQueue  queue_;
    QueueHandle_t     rx_queue_ = nullptr;
    SemaphoreHandle_t tx_done_  = nullptr;
    TaskHandle_t      sender_   = nullptr;
    cmd::Mac          own_mac_{};
    std::atomic<bool> tx_ok_{false};
    std::atomic<bool> cut_flag_{false};

    RxPeer   rx_peers_[cfg::kMaxRxPeers];                  // Wi-Fi task only
    TxPeer   tx_peers_[ESP_NOW_MAX_TOTAL_PEER_NUM];        // sender task only
    uint32_t tx_clock_ = 0;

    std::atomic<int64_t> last_log_us_[kLogKinds] = {};
    std::atomic<uint32_t> c_rx_ok_{0}, c_rx_bad_packet_{0}, c_rx_not_for_me_{0}, c_rx_wrong_direction_{0},
                          c_rx_unpaired_{0}, c_rx_stale_{0}, c_rx_peer_table_full_{0}, c_rx_queue_full_{0},
                          c_tx_ok_{0}, c_tx_failed_{0}, c_tx_rejected_{0};
    static inline EspNowNode *self_ = nullptr;
};

EspNowNode g_node;   // the one instance

}  // namespace

// ---- Public API (declared in comms.hpp) ----

void start() { g_node.start(); }

const Mac &own_mac() { return g_node.own_mac(); }

sendq::PushResult send(const Mac &dest, const void *data, size_t len, sendq::Priority prio,
                       uint8_t retries)
{
    return g_node.send(dest, data, len, prio, retries);
}

QueueHandle_t rx_queue()      { return g_node.rx_queue(); }
bool          cut_requested() { return g_node.cut_requested(); }
void          clear_cut()     { g_node.clear_cut(); }
void          get_stats(Stats &out) { g_node.get_stats(out); }

uint32_t next_counter(cmd::Cmd c)
{
    const size_t i = static_cast<uint8_t>(c);
    if (i >= cmd::kNumCmds) return 0;
    return g_tx_counter[i].fetch_add(1) + 1;
}

}  // namespace comms
