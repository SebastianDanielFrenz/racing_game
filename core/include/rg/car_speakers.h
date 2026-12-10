#pragma once
// rg/car_speakers.h - the character of a car's own speakers for the radio (owner 2026-12-11: "the cockpit view filter should be optional
// and depend on the car"). Data: data/vehicles/car_speakers.json (rg.car_speakers/1), keyed by catalog id; a preset uses its base car's
// entry. A car without an entry has no filter (flat). Engine-neutral, exception-free.
#include <map>
#include <optional>
#include <string>

namespace rg {

struct CarSpeakers {
    double highpass_hz = 0; // 0 = none
    double lowpass_hz = 0;  // 0 = none
    double gain_db = 0;
};

struct CarSpeakerTable {
    std::map<std::string, CarSpeakers> cars;
    // nullptr = no speaker data for this car (flat sound).
    const CarSpeakers* find(const std::string& catalog_id) const {
        const auto it = cars.find(catalog_id);
        return it == cars.end() ? nullptr : &it->second;
    }
};

std::optional<CarSpeakerTable> parse_car_speakers(const std::string& json_text, std::string* err);
std::optional<CarSpeakerTable> load_car_speakers(const std::string& path, std::string* err);

} // namespace rg
