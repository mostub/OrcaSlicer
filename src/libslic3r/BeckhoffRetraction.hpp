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
    double retract_offset { 0 };   // the line ends this much later, or earlier where negative, and the retraction starts there
    double unretract_time { 0 };
    double unretract_length { 0 };
    double unretract_offset { 0 }; // start of the unretraction from the start of the next line, which starts later where positive
    double max_speed { 0 };        // travel speed; 0 is no limit

    bool enabled() const { return retract_time > 0 || unretract_time > 0; }
    bool unretracts_moving() const { return unretract_time > 0 && unretract_length > 0; }

    // How far the retraction reaches beyond the end of the line.
    double wipe_distance() const;
    // Start of the retraction from the end of a line of this length, 0 or negative. It takes at most half of the line and not the
    // first `unretracted` mm, which the unretraction took.
    double retract_begin(double line_length, double unretracted) const;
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
    // "BECKHOFF_UNRETRACT:<refill>": the next move unretracts. Of its filament, the share <refill> only fills the nozzle again.
    // The rest is the line it is on.
    static constexpr std::string_view unretract_tag { "BECKHOFF_UNRETRACT:" };
    static constexpr std::string_view unretract_end_tag { "BECKHOFF_UNRETRACT_END" };
    // "BECKHOFF_LINE_START:<x>,<y>" and "BECKHOFF_LINE_END:<x>,<y>": where a line that an offset made longer or shorter would
    // start or end without it, which is where its seam is. In front of its first move, and behind its last one or in front of
    // the part it is longer by.
    static constexpr std::string_view line_start_tag { "BECKHOFF_LINE_START:" };
    static constexpr std::string_view line_end_tag { "BECKHOFF_LINE_END:" };

    // Where the offsets move an end of a line. The slicer leads the nozzle there and marks the move with offset_tag(), a line of
    // its own in front of it, which the filter takes out.
    enum class LineOffset {
        None,
        ExtendEnd,   // the move belongs to the line in front of the travel
        CutEnd,      // the line ends `cut` mm earlier, where the move leads to; the move is left out
        ExtendStart, // the move belongs to the line behind the travel
        CutStart     // the line starts `cut` mm later, where the move starts; the move is left out
    };
    static std::string offset_tag(LineOffset offset, double cut = 0.);
    // Behind the retraction of a tool change. What follows it is no longer the slicer's own.
    static std::string tool_change_tag();

    explicit BeckhoffRetractionFilter(const BeckhoffRetraction &retraction);
    ~BeckhoffRetractionFilter();

    std::string process(std::string_view gcode);
    std::string flush();

private:
    class Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace Slic3r
