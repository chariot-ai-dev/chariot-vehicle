// channel.hh: how the terminator writes. The channel keeps no queue: the terminator decides at the moment of
// writing which frame is the next, and whatever does not fit now is decided anew later. Only a frame that has
// begun to leave must be finished, or the receiver loses its place in the stream; it can be made invalid. put() and
// resume() are one system call at most: between two of them the terminator always decides again.
#pragma once
#include <cstddef>
#include <cstdint>

namespace mavcore {

enum class Put : uint8_t {
    DONE,       // all of it is with the kernel: out of reach
    BEGUN,      // a part of it, more may fit
    FULL,       // no room now
    AGAIN,      // interrupted before anything was taken: decide anew, and at once
    REFUSED,    // the kernel does not take this frame, or there is nobody to send it to: nothing left
    GONE,       // the connection is closed or another one
};

class Channel {
public:
    virtual ~Channel() = default;
    virtual uint64_t now() = 0;                             // the steady clock, read now, ms
    virtual bool current() = 0;                             // open, and still the connection the terminator knows
    virtual bool unread() = 0;                              // something has been received that it has not seen
    virtual Put  put(const uint8_t* d, size_t n) = 0;       // one frame, only while none is half out
    virtual Put  resume() = 0;                              // the rest of it, as far as it fits
    virtual void spoil() = 0;                               // the frame that is half out ends with a wrong checksum
};

}  // namespace mavcore
