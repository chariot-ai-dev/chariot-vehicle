// output.hh: the two ways from the decided state to the chair, each with an adapter of its own: the lamps hang at the
// camera controllers, the one sounder at the chair controller. An adapter must not wait for anything. Neither exists
// yet, so the only one of each is "none".
#pragma once
#include <cstdint>
#include <memory>
#include <string>

#include "signals/signals.hh"

namespace signals {

class Lamps {
public:
    virtual ~Lamps() = default;
    virtual void show(const State& s) = 0;              // every state that is sent
    virtual uint32_t answering() const = 0;             // SignalState.outputs: a bit for each lamp node, 0: none connected
};

class Sounder {
public:
    virtual ~Sounder() = default;
    virtual void play(Sound s, uint32_t sound_seq) = 0; // once for each new sound_seq: from its beginning
};

class NoLamps : public Lamps {
public:
    void show(const State&) override {}
    uint32_t answering() const override { return 0; }
};

class NoSounder : public Sounder {
public:
    void play(Sound, uint32_t) override {}
};

// nullptr: no adapter of that name
inline std::unique_ptr<Lamps> make_lamps(const std::string& name) {
    if (name == "none") return std::make_unique<NoLamps>();
    return nullptr;
}
inline std::unique_ptr<Sounder> make_sounder(const std::string& name) {
    if (name == "none") return std::make_unique<NoSounder>();
    return nullptr;
}

}  // namespace signals
