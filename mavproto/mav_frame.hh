// mav_frame.hh: MAVLink 2 framing (no Theia, no I/O): the X.25 checksum with crc_extra, an encoder
// (payload truncation), a streaming parser with resynchronisation and counters. MAVLink 1 frames are
// accepted on receive. Signed frames are accepted unverified (the signature is skipped): the links this
// terminates (RPMsg on the board, loopback in SITL) are not signed.
#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

#include "mav_msgs.hh"

namespace mav {

static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "the codecs copy little-endian fields");

constexpr uint8_t kStx2 = 0xFD, kStx1 = 0xFE;
constexpr size_t kMaxFrame = 10 + 255 + 2 + 13;

inline uint16_t crc_acc(uint8_t b, uint16_t crc) {
    uint8_t t = b ^ static_cast<uint8_t>(crc & 0xFF);
    t ^= static_cast<uint8_t>(t << 4);
    return static_cast<uint16_t>((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4));
}
inline uint16_t crc_x25(const uint8_t* p, size_t n, uint16_t crc = 0xFFFF) {
    for (size_t i = 0; i < n; ++i) crc = crc_acc(p[i], crc);
    return crc;
}

struct Frame {
    uint32_t msgid = 0;
    uint8_t  sysid = 0, compid = 0, seq = 0;
    uint8_t  len = 0;              // payload bytes on the wire (after truncation)
    bool     v2 = true;
    uint8_t  payload[255] = {};    // zero-extended: always safe to unpack a full message
};

// Encodes one MAVLink 2 frame; `out` holds kMaxFrame bytes. Returns the frame's size.
inline size_t encode(uint8_t sysid, uint8_t compid, uint8_t seq, uint32_t msgid, uint8_t crc_extra,
                     const uint8_t* payload, uint8_t len, uint8_t* out) {
    while (len > 1 && payload[len - 1] == 0) --len;   // MAVLink 2 truncation; one byte at least
    out[0] = kStx2; out[1] = len; out[2] = 0; out[3] = 0; out[4] = seq;
    out[5] = sysid; out[6] = compid;
    out[7] = msgid & 0xFF; out[8] = (msgid >> 8) & 0xFF; out[9] = (msgid >> 16) & 0xFF;
    std::memcpy(out + 10, payload, len);
    uint16_t crc = crc_acc(crc_extra, crc_x25(out + 1, 9u + len));
    out[10 + len] = crc & 0xFF; out[11 + len] = crc >> 8;
    return 12u + len;
}

template <class M>
size_t encode_msg(uint8_t sysid, uint8_t compid, uint8_t seq, const M& m, uint8_t* out) {
    uint8_t p[255] = {};
    m.pack(p);
    return encode(sysid, compid, seq, M::ID, M::CRC_EXTRA, p, M::LEN, out);
}

template <class M>
bool decode(const Frame& f, M& m) {
    if (f.msgid != M::ID) return false;
    m = M::unpack(f.payload);
    return true;
}

struct ParserStats {
    uint64_t frames = 0;        // good frames of known messages
    uint64_t unknown = 0;       // good frames of dialect messages outside the subset (not decoded)
    uint64_t crc_errors = 0;    // a known id with a bad checksum or length (noise usually starts here)
    uint64_t dropped_bytes = 0; // bytes skipped while searching for a frame start
    // The sequence of one source (sysid, compid; expect(), else the first one seen), unknown messages included:
    uint64_t seq_gaps = 0;      // frames lost
    uint64_t seq_repeats = 0;   // the same number again
    uint64_t seq_late = 0;      // a number of before
    uint64_t seq_restarts = 0;  // two in a row of before: the source counts anew
};

class Parser {
public:
    // Feeds bytes; calls on_frame(const Frame&) for every good frame of a known message.
    template <class F>
    void feed(const uint8_t* data, size_t n, F&& on_frame) {
        buf_.insert(buf_.end(), data, data + n);
        size_t i = 0;
        for (;;) {
            while (i < buf_.size() && buf_[i] != kStx2 && buf_[i] != kStx1) { ++i; ++st_.dropped_bytes; }
            const size_t left = buf_.size() - i;
            if (left < 3) break;
            const uint8_t* p = buf_.data() + i;
            const bool v2 = p[0] == kStx2;
            const size_t hdr = v2 ? 10 : 6;
            const uint8_t len = p[1];
            if (v2 && (p[2] & ~0x01u)) { ++i; ++st_.dropped_bytes; continue; }   // unknown incompat flag
            const size_t sig = (v2 && (p[2] & 0x01)) ? 13 : 0;
            const size_t total = hdr + len + 2 + sig;
            if (left < hdr) break;
            // judge the header before waiting for the body: a false start never holds the stream up
            const uint32_t id = v2 ? (p[7] | (p[8] << 8) | (uint32_t(p[9]) << 16)) : p[5];
            const FrameInfo* info = lookup_frame(id);
            // (MAVLink 2 cuts trailing zeros, but never the first byte)
            if (!info || len > info->len || (v2 && len == 0) || (!v2 && len != info->min_len)) { ++i; ++st_.dropped_bytes; continue; }
            if (left < total) break;
            Frame f;
            f.v2 = v2; f.len = len;
            if (v2) { f.seq = p[4]; f.sysid = p[5]; f.compid = p[6];
                      f.msgid = p[7] | (p[8] << 8) | (uint32_t(p[9]) << 16); }
            else    { f.seq = p[2]; f.sysid = p[3]; f.compid = p[4]; f.msgid = p[5]; }
            const uint16_t crc = crc_acc(info->crc_extra, crc_x25(p + 1, hdr - 1 + len));
            const uint16_t got = p[hdr + len] | (p[hdr + len + 1] << 8);
            if (crc != got) {
                ++st_.crc_errors; ++i; ++st_.dropped_bytes; continue;        // resync one byte on
            }
            if (!lookup(f.msgid)) { ++st_.unknown; track_seq(f); i += total; continue; }   // valid, not terminated here
            std::memcpy(f.payload, p + hdr, len);
            track_seq(f);
            ++st_.frames;
            i += total;
            end_ = base_ + i;
            on_frame(static_cast<const Frame&>(f));
        }
        buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(i));
        base_ += i;
    }
    // What waits at the end of the input for the rest of its frame. A header that is plausible but false, or whose
    // rest was lost, would hold back the good frames behind it: the caller knows the time, and gives it up.
    size_t pending() const { return buf_.size(); }
    template <class F>
    void give_up(F&& on_frame) {        // the first byte of it was no frame start: look on behind it
        if (buf_.empty()) return;
        buf_.erase(buf_.begin()); ++base_; ++st_.dropped_bytes;
        feed(nullptr, 0, on_frame);
    }
    uint64_t head() const { return base_; }              // where pending() begins, in bytes since the beginning
    uint64_t frame_end() const { return end_; }          // in on_frame: where this frame ended
    const ParserStats& stats() const { return st_; }
    // A new connection: a half-received frame and the sequence count are the old one's. The counters stay.
    void reset() { base_ += buf_.size(); buf_.clear(); have_last_ = behind_ = false; have_src_ = expected_; }
    void expect(uint8_t sysid, uint8_t compid) { src_ = static_cast<uint16_t>((sysid << 8) | compid); have_src_ = expected_ = true; }

private:
    void track_seq(const Frame& f) {
        const uint16_t src = static_cast<uint16_t>((f.sysid << 8) | f.compid);
        if (!have_src_) { have_src_ = true; src_ = src; }
        if (src != src_) return;
        const uint8_t before = last_seq_;
        const int8_t step = static_cast<int8_t>(f.seq - before);
        if (!have_last_ || step > 0) {
            if (have_last_) st_.seq_gaps += static_cast<uint64_t>(step - 1);
            have_last_ = true; behind_ = false; last_seq_ = f.seq;
        } else if (step == 0) {
            ++st_.seq_repeats;
        } else if (behind_ && f.seq == static_cast<uint8_t>(behind_seq_ + 1)) {
            ++st_.seq_restarts; behind_ = false; last_seq_ = f.seq;     // or more than 127 lost: not to be told apart
        } else {
            ++st_.seq_late; behind_ = true; behind_seq_ = f.seq;
        }
    }
    std::vector<uint8_t> buf_;
    ParserStats st_;
    uint64_t base_ = 0, end_ = 0;
    bool have_src_ = false, expected_ = false, have_last_ = false, behind_ = false;
    uint16_t src_ = 0;
    uint8_t last_seq_ = 0, behind_seq_ = 0;
};

}  // namespace mav
