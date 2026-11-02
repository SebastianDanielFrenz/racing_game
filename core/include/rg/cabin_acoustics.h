// rg/cabin_acoustics.h - how much a car's cabin insulation quiets the wind and tyre layers, engine-neutral, exception-free.
// Data: data/vehicles/cabin_acoustics.json (rg.cabin_acoustics/1). Owner 2026-11-02: "Every car should get a wind volume
// multiplier that depends on how much sound dampening the car has. The hyper car is as loud as an electric shitbox at
// 40-80 km/h. Same for normal tyre noise."
//
// Model. A car's CABIN LOSS (insertion loss in dB, per path) is
//     loss = shell + sum over its fitted interior parts of  part_loss x mass_factor  + sum over its model options
// - shell: the body's own term (closed saloon 0, small hatchback -0.8 dB wind, open tourer -3 dB wind ...), chosen from the
//   BASE car's body type (a preset shows "sports"/"race" in the browser but is acoustically its base car) or a per-car override;
// - parts: the catalog `interior` map after the garage's weight-reduction choices (rg::FittedPart): a removed part is simply
//   absent (it contributes nothing), a lightened part (stripped dashboard, lightweight door cards) keeps its `factor` of the loss,
//   a swapped part (a lighter seat) is looked up under its new key; a key the table does not list (seats, audio, spare wheel,
//   bonnet) has no acoustic effect;
// - model options: visual-model switches that change the cabin (the folding top "roof" of the tourer).
// Two paths: `wind` (airborne through doors, glass and seals) and `tyre` (the floor / wheelhouse path). The levels in
// wind_noise.json and tyre_sound.json were tuned for the REFERENCE car (car_sedan, stock interior), so the layers are scaled by
//     level_db = reference loss - car loss          (positive = louder than the reference saloon)
//     gain     = 10^(level_db / 20)                  (amplitude), level_db clamped to [min_gain_db, max_gain_db]
// The reference resolves to exactly 0 dB and exactly 1.0: its sound is bit-identical to before this table existed.
// The multiplier applies on EVERY surface (the cabin attenuates whatever reaches it): rg::WindNoise::set_cabin_gain scales the
// wind amplitude, rg::TyreSoundBank::set_cabin_gain the whole tyre layer (roll hiss, tread tone, squeal). Not applied (yet): the
// engine / exhaust voice - the same CabinLevels could be fed to the engine source gain, but the engine path (firewall, intake
// and exhaust radiation) needs its own per-part losses, which this file does not carry.
//
// All numbers are [AS] and carry a one-line source in the data file.
#pragma once

#include "rg/part_mass.h"

#include <map>
#include <optional>
#include <string>
#include <vector>

namespace rg {

struct CabinLoss {
    double wind_db = 0.0;
    double tyre_db = 0.0;
    std::string source;
};

struct CabinAcoustics {
    std::string format;
    std::map<std::string, CabinLoss> parts;          // part_masses.json key -> insertion loss
    std::map<std::string, CabinLoss> shells;         // shell name -> term (may be negative: worse than the reference saloon)
    std::map<std::string, std::string> body_type_shell; // catalog body_type -> shell name
    std::map<std::string, std::string> car_shell;    // base car id -> shell name (overrides body_type_shell)
    std::map<std::string, CabinLoss> model_options;  // catalog model option -> extra loss when the option is on
    std::string reference_shell;                     // the reference car's shell
    std::map<std::string, std::string> reference_interior; // the reference car's slot -> part key
    double min_gain_db = -12.0, max_gain_db = 24.0;

    // The cabin loss (dB) of a car; false + *err on an unknown shell name. Parts are summed in slot order, so the
    // result does not depend on the order of `trim`.
    [[nodiscard]] bool loss(const std::string& shell, const std::vector<FittedPart>& trim, const std::vector<std::string>& model_options,
                            CabinLoss& out, std::string* err) const;
    // The shell for a car: the car_shell override of `base_car_id`, else body_type_shell[`base_body_type`]. false + *err when neither exists.
    [[nodiscard]] bool shell_for(const std::string& base_car_id, const std::string& base_body_type, std::string& shell, std::string* err) const;
};

// What the audio layers need for one car.
struct CabinLevels {
    double wind_db = 0.0;   // louder than the reference saloon by this much (negative = quieter)
    double tyre_db = 0.0;
    double wind_gain = 1.0; // 10^(db/20), after the clamp
    double tyre_gain = 1.0;
};

// 10^(db/20) with db clamped to [min_gain_db, max_gain_db]; non-finite -> 1.0.
double cabin_gain_from_db(const CabinAcoustics& table, double db);

// Levels of a car from its resolved cabin. false + *err on an unknown shell.
bool cabin_levels(const CabinAcoustics& table, const std::string& shell, const std::vector<FittedPart>& trim,
                  const std::vector<std::string>& model_options, CabinLevels& out, std::string* err);

// Strict, exception-free. nullopt + *err on a bad file (wrong format, unknown key, a missing or untagged source, a number out of
// range, a body type / car pointing at an unknown shell, a reference that names an unknown part or shell).
std::optional<CabinAcoustics> load_cabin_acoustics(const std::string& path, std::string* err);
std::optional<CabinAcoustics> parse_cabin_acoustics(const std::string& json_text, const std::string& origin, std::string* err);

} // namespace rg
