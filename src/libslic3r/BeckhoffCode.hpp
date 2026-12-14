#pragma once

#include <iosfwd>
#include <string>

namespace Slic3r {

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
void beckhoff_code_convert(std::istream &in, std::ostream &out);

// Rewrites the G-code file at `path` in place (via a temporary file next to it).
// Throws Slic3r::RuntimeError on I/O errors.
void beckhoff_code_convert_file(const std::string &path);

} // namespace Slic3r
