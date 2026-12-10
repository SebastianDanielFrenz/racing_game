#pragma once
// rg/car_speakers.h - the sound of the car's audio system for the radio (owner 2026-12-11: the speaker system is an upgradable part:
// HiFi and typical sound profiles). Data: data/vehicles/car_speakers.json (rg.car_speakers/2), one profile per audio part of the part-mass
// tree (the `audio` slot: audio_basic, audio_system, ..., chosen with the setup option trim_audio). A profile is a high-pass, a
// low-pass, a six-band EQ (32 / 100 / 320 / 1000 / 3200 / 10000 Hz, dB) and a gain. A profile with everything zero is HiFi: the radio is
// played 1:1 (the player bypasses every filter effect). No audio part fitted (removed) = no speakers: the radio is silent. A car whose model
// has no audio part has no profile and is played flat. Engine-neutral, exception-free.
#include <array>
#include <map>
#include <optional>
#include <string>

namespace rg {

inline constexpr int kSpeakerEqBands = 6;
inline constexpr double kSpeakerEqHz[kSpeakerEqBands] = {32, 100, 320, 1000, 3200, 10000};

struct SpeakerProfile {
    double highpass_hz = 0; // 0 = none
    double lowpass_hz = 0;  // 0 = none
    double gain_db = 0;
    std::array<double, kSpeakerEqBands> eq_db{};
    bool muted = false;     // no speakers at all
    // True when the profile changes nothing: the radio is played exactly as the file (HiFi).
    [[nodiscard]] bool is_flat() const {
        if (muted || highpass_hz != 0 || lowpass_hz != 0 || gain_db != 0) return false;
        for (double g : eq_db) if (g != 0) return false;
        return true;
    }
};

struct CarSpeakerTable {
    std::map<std::string, SpeakerProfile> profiles; // by audio part key
    const SpeakerProfile* find(const std::string& audio_part_key) const {
        const auto it = profiles.find(audio_part_key);
        return it == profiles.end() ? nullptr : &it->second;
    }
};

std::optional<CarSpeakerTable> parse_car_speakers(const std::string& json_text, std::string* err);
std::optional<CarSpeakerTable> load_car_speakers(const std::string& path, std::string* err);

// The profile of the car as fitted: `audio_part_key` = the key in the audio slot ("" = the slot is empty), `slot_exists` = the car's
// model has an audio slot at all. nullopt = no profile (flat); a muted profile = the radio is off.
std::optional<SpeakerProfile> speaker_profile_for(const CarSpeakerTable& table, bool slot_exists, const std::string& audio_part_key);

} // namespace rg
