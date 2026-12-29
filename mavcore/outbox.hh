// outbox.hh: how the terminator hands frames to the byte channel. A channel can be full for a while, so
// what has not left yet stays under the terminator's control: it can be replaced, withdrawn and expires.
#pragma once
#include <cstddef>
#include <cstdint>

namespace mavcore {

// STOP (HOLD, disarm) leaves before CONTROL (every other request, the heartbeat), CONTROL before MOTION.
enum class Out : uint8_t { STOP, CONTROL, MOTION };

constexpr uint64_t kNever = ~uint64_t(0);        // no expiry

class Outbox {
public:
    virtual ~Outbox() = default;
    // Takes ONE frame and sends what the kernel takes; false: not taken (closed, no peer, no room). `key`
    // names what the frame is about: an unsent frame of the same key is replaced (0: never). There is one
    // MOTION frame, the latest. A frame that has not begun to leave by `expires_ms` does not leave.
    virtual bool send(Out kind, uint64_t key, const uint8_t* d, size_t n, uint64_t now_ms, uint64_t expires_ms) = 0;
    virtual bool pending(uint64_t key) = 0;      // taken, and not yet completely handed to the kernel
    virtual void cancel(uint64_t key) = 0;       // withdraw it; a half-sent one ends with a bad checksum
    virtual void cancel_motion() = 0;
    virtual void cancel_all() = 0;
};

}  // namespace mavcore
