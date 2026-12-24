#pragma once
/*
 * Priority send queue built on a doubly linked list.
 *
 *   head  <->  [High] <-> [High] <-> [Normal] <-> [Low]  <->  tail
 *   (sent first)                                  (evicted first)
 *
 * - Higher priority is closer to the head; FIFO among equal priorities.
 * - push(): walks backward from the tail, so the common case (same or lower
 *   priority than what is already queued) is O(1). Only urgent messages
 *   jumping the line walk further.
 * - pop(): O(1) from the head.
 * - When full, the tail (lowest priority, newest) is evicted in O(1) if the
 *   incoming message outranks it; otherwise the incoming message is rejected.
 * - Bounded size, mutex protected, never blocks on the radio. No ESP-IDF
 *   dependencies, so it can be unit-tested on a host machine.
 */

#include <array>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <new>

namespace sendq {

constexpr size_t kMacLen = 6;     // == ESP_NOW_ETH_ALEN
constexpr size_t kMaxData = 250;  // == ESP_NOW_MAX_DATA_LEN

enum class Priority : uint8_t { Low = 0, Normal = 1, High = 2, Critical = 3 };

struct Message {
    std::array<uint8_t, kMacLen> dest{};
    std::array<uint8_t, kMaxData> data{};
    uint8_t len = 0;
    Priority priority = Priority::Normal;
    uint8_t retries = 0;  // extra attempts after the first failure
};

enum class PushResult {
    Ok,         // queued
    OkEvicted,  // queued, a lower-priority message was dropped to make room
    Full,       // rejected: queue full and nothing of lower priority to evict
    NoMem,      // rejected: heap allocation failed
    Invalid,    // rejected before queueing: bad argument or sender not started (never returned by SendQueue itself)
};

class SendQueue {
public:
    explicit SendQueue(size_t capacity) : capacity_(capacity) {}
    ~SendQueue() { clear(); }

    SendQueue(const SendQueue &) = delete;
    SendQueue &operator=(const SendQueue &) = delete;

    PushResult push(const Message &msg)
    {
        Node *n = new (std::nothrow) Node(msg);  // allocate outside the checks
        if (n == nullptr) {
            return PushResult::NoMem;
        }

        std::lock_guard<std::mutex> lock(mtx_);
        PushResult result = PushResult::Ok;

        if (size_ >= capacity_) {
            if (tail_ == nullptr || !(tail_->msg.priority < msg.priority)) {
                delete n;
                return PushResult::Full;
            }
            unlink_and_delete(tail_);  // O(1) thanks to the prev pointer
            result = PushResult::OkEvicted;
        }

        // Walk back from the tail past every lower-priority node.
        Node *pos = tail_;
        while (pos != nullptr && pos->msg.priority < msg.priority) {
            pos = pos->prev;
        }

        // Insert n right after pos (pos == nullptr means new head).
        n->prev = pos;
        n->next = (pos != nullptr) ? pos->next : head_;
        if (n->prev != nullptr) n->prev->next = n; else head_ = n;
        if (n->next != nullptr) n->next->prev = n; else tail_ = n;
        ++size_;
        return result;
    }

    // Removes the highest-priority (oldest among equals) message. O(1).
    bool pop(Message &out)
    {
        std::lock_guard<std::mutex> lock(mtx_);
        if (head_ == nullptr) {
            return false;
        }
        out = head_->msg;
        unlink_and_delete(head_);
        return true;
    }

    size_t size() const
    {
        std::lock_guard<std::mutex> lock(mtx_);
        return size_;
    }

    void clear()
    {
        std::lock_guard<std::mutex> lock(mtx_);
        while (head_ != nullptr) {
            unlink_and_delete(head_);
        }
    }

private:
    struct Node {
        explicit Node(const Message &m) : msg(m) {}
        Node *prev = nullptr;
        Node *next = nullptr;
        Message msg;
    };

    void unlink_and_delete(Node *n)  // caller holds the lock
    {
        if (n->prev != nullptr) n->prev->next = n->next; else head_ = n->next;
        if (n->next != nullptr) n->next->prev = n->prev; else tail_ = n->prev;
        delete n;
        --size_;
    }

    mutable std::mutex mtx_;
    Node *head_ = nullptr;
    Node *tail_ = nullptr;
    size_t size_ = 0;
    const size_t capacity_;
};

}  // namespace sendq