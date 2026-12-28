#pragma once

#include <array>
#include <memory>
#include <string>
#include <string_view>

namespace Slic3r {

class ConfigBase;
class DynamicPrintConfig;

// Retraction and unretraction as moves of a set duration instead of standing still, see docs/HLSD/beckhoff-retraction.md.
// Times are in ms, lengths and offsets in mm, speeds in mm/s. A time of 0 leaves that part standing still.
struct BeckhoffRetraction
{
    // Slowest speed of such a move: a shorter move takes less than its time.
    static constexpr double min_speed = 1.;
    // The amount of filament and the speed of every retraction for Beckhoffcode. The file states neither the amount nor, for
    // a move that stands still, a duration, so these only show in the preview.
    static constexpr double amount         = 1.;   // mm of filament
    static constexpr double standing_speed = 100.; // mm/s

    // The general options that have no effect for Beckhoffcode; a filament overrides them with "filament_" in front.
    static constexpr std::array<const char *, 8> replaced_options { "retraction_length", "retract_restart_extra",
        "retraction_speed", "deretraction_speed", "wipe", "wipe_distance", "retract_before_wipe", "retract_after_wipe" };

    double retract_time { 0 };
    double wipe_length { 0 };
    double retract_offset { 0 };   // start of the retraction from the end of the line, negative is on the line
    double unretract_time { 0 };
    double unretract_length { 0 };
    double unretract_offset { 0 }; // start of the unretraction from the start of the next line, positive is on the line
    double max_speed { 0 };        // travel speed; 0 is no limit

    bool enabled() const { return retract_time > 0 || unretract_time > 0; }
    bool unretracts_moving() const { return unretract_time > 0 && unretract_length > 0; }

    // How far the nozzle follows the printed line behind its end: up to the end of the retraction.
    double wipe_distance() const;
    // The same behind a line of this length. A short line leaves less room for the start of the retraction on it.
    double wipe_distance(double line_length) const;
    // How far the unretraction may reach into a line, which keeps its end for its own retraction.
    double unretract_limit(double line_length) const;
    // Start of the unretraction from the start of the line, negative in front of it. A line too short for it moves it back.
    double unretract_begin(double line_length) const;

    // Reads the beckhoff_* options and the travel speed; an option the configuration does not hold counts as 0.
    static BeckhoffRetraction from_config(const ConfigBase &config);

    // For the Beckhoffcode flavor: replaces the general retraction options, and what a filament overrides of them, by the
    // values the Beckhoff retraction works with. Every other flavor keeps its configuration.
    static void replace_retraction_options(DynamicPrintConfig &config);
};

// Moves the standing retractions and unretractions of a G-code stream into moves of the set duration.
//
// The input is the G-code of the slicer after every other filter, cut anywhere. All lines but the divided and the replaced
// moves are passed on as they are, in their order. The filter holds back a line of the print until the travel behind it and
// the next line are complete, so flush() has to follow the last input.
//
// The moves of a retraction or unretraction stand between tags, which GCodeProcessor reads.
class BeckhoffRetractionFilter
{
public:
    // Comments, without the ';'. The next moves up to retract_end_tag retract.
    static constexpr std::string_view retract_start_tag { "BECKHOFF_RETRACT_START" };
    static constexpr std::string_view retract_end_tag { "BECKHOFF_RETRACT_END" };
    // "BECKHOFF_UNRETRACT:<refill>,<displaced>": the next move unretracts. Of its filament, the share <refill> only fills the
    // nozzle again and the share <displaced> belongs to a line whose end the retraction took. The rest is the line it is on.
    static constexpr std::string_view unretract_tag { "BECKHOFF_UNRETRACT:" };
    static constexpr std::string_view unretract_end_tag { "BECKHOFF_UNRETRACT_END" };

    explicit BeckhoffRetractionFilter(const BeckhoffRetraction &retraction);
    ~BeckhoffRetractionFilter();

    std::string process(std::string_view gcode);
    std::string flush();

private:
    class Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace Slic3r
