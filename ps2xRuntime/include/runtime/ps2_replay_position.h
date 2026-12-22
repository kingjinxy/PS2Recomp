// Where a recorded input belongs, whatever the loading speed: played frames (the in-game timer moved), then changes of
// the main loop's state since, then frames since that. Silent Hill 2, retail NTSC-U v2.01 (docs/walkthrough.md).
#pragma once
#include <compare>
#include <cstdint>
#include <cstring>

struct Ps2ReplayPosition
{
    static constexpr uint32_t kFrame = 0x1101BACu, kState = 0x1101B84u, kTimer = 0x12361F4u, kSeed = 0x2D4898u;
    struct Key
    {
        uint32_t played = 0, states = 0, frames = 0;
        auto operator<=>(const Key &) const = default;
    } key;
    uint32_t frame = 0, timer = 0, state[2] = {};

    static uint32_t word(const uint8_t *ram, uint32_t a) // guest RAM is little-endian on every host
    {
        return ram[a] | ram[a + 1] << 8 | ram[a + 2] << 16 | static_cast<uint32_t>(ram[a + 3]) << 24;
    }
    float seconds() const
    {
        float f;
        std::memcpy(&f, &timer, 4);
        return f;
    }
    // Call as often as wanted; it moves on when the game's frame counter does. True if a frame was played.
    bool update(const uint8_t *ram)
    {
        const uint32_t f = word(ram, kFrame);
        if (f == frame)
            return false;
        frame = f;
        const uint32_t t = word(ram, kTimer), s0 = word(ram, kState), s1 = word(ram, kState + 4);
        const bool played = t != timer && t != 0u; // 0: a new game resets it
        if (played)
            ++key.played, key.states = key.frames = 0;
        else if (s0 != state[0] || s1 != state[1])
            ++key.states, key.frames = 0;
        else
            ++key.frames;
        timer = t, state[0] = s0, state[1] = s1;
        return played;
    }
};
