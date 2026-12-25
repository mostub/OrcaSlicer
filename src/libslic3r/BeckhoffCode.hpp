#pragma once

#include <iosfwd>
#include <string>
#include <vector>

namespace Slic3r {

class ConfigBase;

// Retraction and unretraction as moves of a set duration instead of standing still, see docs/HLSD/beckhoff-retraction.md.
// Times are in ms, lengths and offsets in mm, speeds in mm/s. A time of 0 leaves that part as the G-code has it.
struct BeckhoffRetraction
{
    // Slowest speed of such a move: a shorter move takes less than its time.
    static constexpr double min_speed = 1.;

    double retract_time { 0 };
    double wipe_length { 0 };
    double retract_offset { 0 };   // start of the retraction from the end of the line, negative is on the line
    double unretract_time { 0 };
    double unretract_length { 0 };
    double unretract_offset { 0 }; // end of the unretraction from the start of the next line, positive is on the line
    double max_speed { 0 };        // travel speed; 0 is no limit

    bool enabled() const { return retract_time > 0 || unretract_time > 0; }

    // Reads the beckhoff_* options and the travel speed; an option the configuration does not hold counts as 0.
    static BeckhoffRetraction from_config(const ConfigBase &config);
};

// "Beckhoffcode": reduces a generated G-code stream to the subset a Beckhoff TwinCAT controller accepts.
//
// Output layout: "G90", "M82", then only G1 / G2 / G3 moves, finally "M30". No comments, no empty lines,
// no line numbers.
// - G0 / G00 / G01 become G1, G02 / G03 become G2 / G3. Every other command is dropped.
// - F values of the input are kept. If the first move has none, "F1000" is appended to it.
// - The E axis only encodes a direction. The first change of the input E value yields +-0.00001, every
//   further increase adds 0.00001 to the previous output value, every decrease subtracts 0.00001, an
//   unchanged value repeats the previous output value. Moves without E stay without E. M82 / M83 select
//   absolute / relative input E, G92 E only resets the reference of the input, never the output value.
// - Numbers are written with at most 5 decimals, trailing zeros removed.
// - `retraction` moves the standing retractions and unretractions into the moves next to them.
// If `line_map` is given, it receives one entry per input line: the 1-based number of the last output
// line written up to and including that input line (the G-code window uses it to follow the converted text).
void beckhoff_code_convert(std::istream &in, std::ostream &out, std::vector<size_t> *line_map = nullptr,
                           const BeckhoffRetraction &retraction = {});

// Rewrites the G-code file at `path` in place (via a temporary file next to it).
// Throws Slic3r::RuntimeError on I/O errors.
void beckhoff_code_convert_file(const std::string &path, const BeckhoffRetraction &retraction = {});

} // namespace Slic3r
