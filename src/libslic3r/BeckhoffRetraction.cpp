#include "BeckhoffRetraction.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <initializer_list>
#include <iterator>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include "BeckhoffCodeText.hpp"
#include "Config.hpp"
#include "PrintConfig.hpp"

namespace Slic3r {

using namespace BeckhoffCodeText;

namespace {

constexpr double pi          = 3.14159265358979323846;
constexpr double e_epsilon   = 1e-9;
constexpr double min_length  = 1e-6;  // mm, a shorter move stands still
constexpr double snap_length = 0.002; // mm, a split this close to the end of a move is made at that end
constexpr double level_snap  = 0.02;  // mm, the rounding of a wipe or an approach of many short moves

constexpr std::string_view                offset_tag_start { "BECKHOFF_OFFSET:" };
constexpr std::string_view                tool_change_name { "TOOL_CHANGE" };
constexpr std::array<std::string_view, 5> offset_names { "", "EXTEND_END", "CUT_END", "EXTEND_START", "CUT_START" };

using LineOffset = BeckhoffRetractionFilter::LineOffset;

// What a move does along the path the nozzle takes.
enum class Direction { None, Extrude, Retract };

// One line of the G-code: a G1 / G2 / G3, or any other line, which takes no part in the path.
struct Move
{
    std::string           line;        // input line; empty for a piece of a divided move
    std::string           command;     // G1, G2 or G3, empty for any other line
    std::string           tag_before;  // comments of the filter around the move
    std::string           tag_after;
    std::array<double, 3> from { 0, 0, 0 };
    std::array<double, 3> to { 0, 0, 0 };
    std::array<bool, 3>   axis { false, false, false }; // axis words of the move
    std::array<double, 2> center { 0, 0 };              // arcs only
    double                sweep { 0 };                  // arcs only, radians, counter clockwise is positive
    double                length { 0 };                 // mm of the XYZ path
    double                f { 0 };                      // feedrate that applies to the move
    bool                  has_f { false };
    bool                  has_e { false };
    double                e { 0 };                      // mm of filament
    double                input_e { 0 };                // the same in the input
    double                input_word { 0 };             // E word of the input
    LineOffset            offset { LineOffset::None };
    double                cut { 0 };                    // mm, see LineOffset
    double                flow { 0 };                   // E per mm of the input
    double                input_f { 0 };                // mm/min of the input

    bool is_other() const { return command.empty(); }
    bool is_piece() const { return !is_other() && line.empty(); }
    bool is_arc() const { return command == "G2" || command == "G3"; }
    Direction direction() const { return e > e_epsilon ? Direction::Extrude : e < -e_epsilon ? Direction::Retract : Direction::None; }
    bool stands() const { return length <= min_length; }
    // A piece or a move that lost its own E or F word is written from its values.
    void rebuild() { line.clear(); }

    std::array<double, 3> point_at(double t) const
    {
        std::array<double, 3> p = to;
        if (t >= 1.)
            return p;
        for (size_t i = 0; i < 3; ++i)
            p[i] = from[i] + (to[i] - from[i]) * t;
        if (is_arc()) {
            const double dx = from[0] - center[0], dy = from[1] - center[1];
            const double c = std::cos(sweep * t), s = std::sin(sweep * t);
            p[0] = center[0] + dx * c - dy * s;
            p[1] = center[1] + dx * s + dy * c;
        }
        return p;
    }

    // Cuts the move at `at` mm of its length; this keeps the first part, the second is returned.
    Move split(double at)
    {
        const double t   = at / length;
        const auto   mid = point_at(t);
        Move         rest = *this;
        if (is_arc())
            // A full turn may name Z alone, its parts end elsewhere.
            axis[0] = axis[1] = rest.axis[0] = rest.axis[1] = true;
        rest.from   = mid;
        rest.sweep  = sweep * (1. - t);
        rest.length = length - at;
        to          = mid;
        sweep *= t;
        length = at;
        rest.e = e * (1. - t);
        e *= t;
        rebuild();
        rest.rebuild();
        return rest;
    }
};

double path_length(const std::vector<Move> &moves)
{
    double length = 0;
    for (const Move &move : moves)
        length += move.length;
    return length;
}

// A stretch of the path, in mm from the end of the line before the travel.
struct Window
{
    double begin { 0 };
    double end { 0 };
    bool   valid() const { return end - begin > min_length; }
    bool   contains(double position) const { return valid() && position > begin && position < end; }
    bool   touches(double position) const { return valid() && position > begin - min_length && position < end + min_length; }
};

// Divides the moves, the first of which starts at `start`, at the given positions.
void split_at(std::vector<Move> &moves, double start, const std::vector<double> &positions)
{
    std::vector<Move> result;
    result.reserve(moves.size() + positions.size());
    for (Move &move : moves) {
        const double end = start + move.length;
        for (double position : positions) // ascending
            if (position > start + min_length && position < end - min_length) {
                Move rest = move.split(position - start);
                result.push_back(std::move(move));
                move  = std::move(rest);
                start = position;
            }
        result.push_back(std::move(move));
        start = end;
    }
    moves = std::move(result);
}

} // namespace

class BeckhoffRetractionFilter::Impl
{
public:
    explicit Impl(const BeckhoffRetraction &retraction) : m_retraction(retraction) {}

    std::string process(std::string_view gcode)
    {
        size_t begin = 0;
        for (size_t end = gcode.find('\n'); end != std::string_view::npos; end = gcode.find('\n', begin)) {
            if (m_incomplete.empty())
                process_line(std::string(gcode.substr(begin, end - begin)));
            else {
                m_incomplete.append(gcode.substr(begin, end - begin));
                process_line(std::exchange(m_incomplete, {}));
            }
            begin = end + 1;
        }
        m_incomplete.append(gcode.substr(begin));
        return std::exchange(m_out, {});
    }

    std::string flush()
    {
        write_collected();
        // A last line without a line end is no move of the slicer.
        m_out += std::exchange(m_incomplete, {});
        return std::exchange(m_out, {});
    }

private:
    void process_line(std::string raw)
    {
        const size_t comment = raw.find(';');
        if (comment != std::string::npos && raw.find_first_not_of(" \t") == comment) {
            if (process_offset_tag(std::string_view(raw).substr(comment + 1)))
                return;
            process_comment(std::string_view(raw).substr(comment + 1));
        }

        std::string_view code = std::string_view(raw).substr(0, comment);
        if (!code.empty() && code.back() == '\r')
            code.remove_suffix(1);
        const std::vector<Token> tokens = tokenize(code);
        Move                     move;
        if (!tokens.empty()) {
            move.command = move_command(tokens.front().view);
            if (!move.command.empty())
                parse_move(move, tokens);
            else
                parse_state(tokens);
        }
        move.line = std::move(raw);
        if (!move.is_other())
            std::tie(move.offset, move.cut) = std::exchange(m_next_offset, {});
        if (m_untouched || (move.is_other() && m_line.empty() && m_travel.empty() && m_next_line.empty()))
            write(move);
        else if (move.is_other())
            (m_in_travel ? m_travel : m_next_line).push_back(std::move(move));
        else
            add(std::move(move));
    }

    bool process_offset_tag(std::string_view comment)
    {
        if (comment.substr(0, offset_tag_start.size()) != offset_tag_start)
            return false;
        comment.remove_prefix(offset_tag_start.size());
        comment = comment.substr(0, comment.find('\r'));
        if (comment == tool_change_name) {
            // The retraction is complete; the unretraction behind the tool change stands still.
            if (!m_untouched && m_in_travel)
                finish_travel();
            return true;
        }
        const size_t colon = comment.find(':');
        double       cut   = 0.;
        if (colon != std::string_view::npos)
            parse_number(comment.substr(colon + 1), cut);
        const auto name = std::find(offset_names.begin(), offset_names.end(), comment.substr(0, colon));
        m_next_offset   = { name == offset_names.end() ? LineOffset::None : LineOffset(name - offset_names.begin()), cut };
        return true;
    }

    // Custom G-code and the prime tower keep their standing retractions.
    void process_comment(std::string_view comment)
    {
        if (!comment.empty() && comment.back() == '\r')
            comment.remove_suffix(1);
        const auto starts_with = [&comment](std::string_view tag) { return comment.substr(0, tag.size()) == tag; };
        for (std::string_view tag : {std::string_view("TYPE:"), std::string_view(" FEATURE: ")})
            if (starts_with(tag)) {
                const std::string_view role = comment.substr(tag.size());
                set_untouched(role == "Custom" || role == "Prime tower");
                return;
            }
        if (starts_with("LAYER_CHANGE") || starts_with(" CHANGE_LAYER") || starts_with(" WIPE_TOWER_END"))
            set_untouched(false);
        else if (starts_with(" WIPE_TOWER_START"))
            set_untouched(true);
    }

    void set_untouched(bool untouched)
    {
        if (untouched && !m_untouched)
            write_collected();
        m_untouched = untouched;
    }

    void parse_state(const std::vector<Token> &tokens)
    {
        std::string command(tokens.front().view);
        std::transform(command.begin(), command.end(), command.begin(), [](unsigned char c) { return char(std::toupper(c)); });
        double e = 0;
        if (command == "M82")
            m_absolute = true;
        else if (command == "M83")
            m_absolute = false;
        else if (command == "G92") {
            if (find_axis_token(tokens, 'E', e) >= 0)
                m_last_e = e;
        } else if (command.size() > 1 && command[0] == 'T' && std::isdigit(static_cast<unsigned char>(command[1])))
            m_tool_change = true;
    }

    void parse_move(Move &move, const std::vector<Token> &tokens)
    {
        double e   = 0;
        move.has_e = find_axis_token(tokens, 'E', e) >= 0;
        if (move.has_e) {
            move.input_word = e;
            move.e          = m_absolute ? e - m_last_e : e;
            if (m_absolute)
                m_last_e = e;
        }
        double f   = 0;
        move.has_f = find_axis_token(tokens, 'F', f) >= 0;
        if (move.has_f)
            m_f = f;
        move.input_e = move.e;
        move.f       = m_f;
        move.from = m_position;
        move.to   = m_position;

        double i = 0, j = 0, r = 0;
        for (size_t n = 1; n < tokens.size(); ++n) {
            const std::string_view word  = tokens[n].view;
            double                 value = 0;
            if (word.size() < 2 || !parse_number(word.substr(1), value))
                continue;
            switch (std::toupper(static_cast<unsigned char>(word[0]))) {
            case 'X': move.to[0] = value; move.axis[0] = true; break;
            case 'Y': move.to[1] = value; move.axis[1] = true; break;
            case 'Z': move.to[2] = value; move.axis[2] = true; break;
            case 'I': i = value; break;
            case 'J': j = value; break;
            case 'R': r = value; break;
            default: break;
            }
        }
        m_position = move.to;

        const double dx = move.to[0] - move.from[0], dy = move.to[1] - move.from[1], dz = move.to[2] - move.from[2];
        double       flat = std::hypot(dx, dy);
        if (move.is_arc()) {
            const double turn = move.command == "G3" ? 1. : -1.;
            if (r != 0. && i == 0. && j == 0. && flat > 0.) {
                // The centre lies left of the chord for the short counter clockwise arc; a negative radius takes the long one.
                const double height = std::sqrt(std::max(0., r * r - flat * flat / 4.)) * turn * (r > 0. ? 1. : -1.);
                i = dx / 2. - dy / flat * height;
                j = dy / 2. + dx / flat * height;
            }
            move.center = {move.from[0] + i, move.from[1] + j};
            double sweep = std::atan2(move.to[1] - move.center[1], move.to[0] - move.center[0]) - std::atan2(-j, -i);
            while (sweep * turn <= 1e-9)
                sweep += turn * 2. * pi;
            while (sweep * turn > 2. * pi + 1e-9)
                sweep -= turn * 2. * pi;
            move.sweep = sweep;
            flat       = std::hypot(i, j) * std::abs(sweep);
        }
        move.length  = std::hypot(flat, dz);
        move.flow    = move.stands() ? 0. : move.e / move.length;
        move.input_f = m_f;
    }

    // Collects a line, the travel after it and the next line; the travel is written once the next line is complete, since
    // the unretraction may reach into that line.
    void add(Move move)
    {
        const bool extrudes = move.direction() == Direction::Extrude;
        if (m_in_travel) {
            if (!extrudes) {
                m_travel.push_back(std::move(move));
                return;
            }
            m_in_travel = false;
            if (move.stands()) {
                m_travel.push_back(std::move(move));
                return;
            }
        } else if (move.direction() == Direction::Retract || (!move.has_e && !move.stands())) {
            finish_travel();
            m_line = std::move(m_next_line);
            m_next_line.clear();
            m_in_travel   = true;
            m_travel.push_back(std::move(move));
            return;
        }
        m_next_line.push_back(std::move(move));
    }

    // Writes everything collected.
    void write_collected()
    {
        finish_travel();
        write(m_next_line);
        m_next_line.clear();
        m_in_travel = true;
    }

    // Moves the retraction and unretraction of the collected travel into their windows and writes it with the line before.
    void finish_travel()
    {
        m_next_unretracted = 0.;
        apply_offsets();
        if (!m_tool_change)
            place_windows();
        m_tool_change      = false;
        m_line_unretracted = m_next_unretracted;
        write(m_line);
        write(m_travel);
        m_line.clear();
        m_travel.clear();
    }

    // Takes the moves marked this way out of the travel.
    std::vector<Move> take(LineOffset offset)
    {
        std::vector<Move> taken;
        for (auto it = m_travel.begin(); it != m_travel.end();)
            if (it->offset == offset) {
                taken.push_back(std::move(*it));
                it = m_travel.erase(it);
            } else
                ++it;
        return taken;
    }

    // Makes the moves a part of the line, with the flow and the speed the line has in `nearest`.
    static void extrude_like(std::vector<Move> &moves, const Move &nearest)
    {
        for (Move &move : moves)
            set_timed(move, nearest.flow * move.length, nearest.input_f);
    }

    static Move line_tag(std::string_view tag, const std::array<double, 3> &point)
    {
        Move move;
        move.line = ";" + std::string(tag) + format_number(point[0]) + "," + format_number(point[1]);
        return move;
    }

    // Leaves out the part of the line in front of `at` or behind it, in mm from its start.
    static void leave_out(std::vector<Move> &line, double at, bool in_front)
    {
        double position = 0.;
        for (const Move &move : line) {
            position += move.length;
            if (std::abs(position - at) < snap_length) {
                at = position;
                break;
            }
        }
        split_at(line, 0., { at });
        position = 0.;
        line.erase(std::remove_if(line.begin(), line.end(), [&](const Move &move) {
            const double middle = position + move.length / 2.;
            position += move.length;
            return !move.is_other() && !move.stands() && (middle < at) == in_front;
        }), line.end());
    }

    // Makes the lines around the travel longer or shorter where the slicer marked it.
    void apply_offsets()
    {
        const auto extrudes = [](const Move &move) { return move.direction() == Direction::Extrude && !move.stands(); };
        if (const auto last = std::find_if(m_line.rbegin(), m_line.rend(), extrudes); last != m_line.rend()) {
            const Move end = *last;
            if (std::vector<Move> moves = take(LineOffset::ExtendEnd); !moves.empty()) {
                extrude_like(moves, end);
                m_line.push_back(line_tag(BeckhoffRetractionFilter::line_end_tag, end.to));
                m_line.insert(m_line.end(), std::make_move_iterator(moves.begin()), std::make_move_iterator(moves.end()));
            }
            if (const std::vector<Move> moves = take(LineOffset::CutEnd); !moves.empty())
                if (const double at = path_length(m_line) - moves.front().cut; at > min_length) {
                    leave_out(m_line, at, false);
                    m_line.push_back(line_tag(BeckhoffRetractionFilter::line_end_tag, end.to));
                }
        }
        auto first = std::find_if(m_next_line.begin(), m_next_line.end(), extrudes);
        if (first == m_next_line.end())
            return;
        const Move start = *first;
        if (std::vector<Move> moves = take(LineOffset::ExtendStart); !moves.empty()) {
            extrude_like(moves, start);
            moves.insert(moves.begin(), line_tag(BeckhoffRetractionFilter::line_start_tag, start.from));
            m_next_line.insert(first, std::make_move_iterator(moves.begin()), std::make_move_iterator(moves.end()));
            return;
        }
        const auto cut = std::find_if(m_travel.begin(), m_travel.end(), [](const Move &move) { return move.offset == LineOffset::CutStart; });
        // On a line too short for it the nozzle travels back to the start.
        if (cut == m_travel.end() || path_length(m_next_line) - cut->cut <= min_length)
            return;
        leave_out(m_next_line, cut->cut, true);
        take(LineOffset::CutStart);
        first = std::find_if(m_next_line.begin(), m_next_line.end(), extrudes);
        // The slicer measures an arc along its chords, but an arc has to start on its circle.
        if (first->is_arc())
            if (const auto last = std::find_if(m_travel.rbegin(), m_travel.rend(), [](const Move &move) { return !move.stands(); });
                last != m_travel.rend()) {
                last->to      = first->from;
                last->axis[0] = last->axis[1] = true;
                last->rebuild();
            }
        m_next_line.insert(first, line_tag(BeckhoffRetractionFilter::line_start_tag, start.from));
    }

    void place_windows()
    {
        const auto   is_unretraction = [](const Move &move) { return move.direction() == Direction::Extrude; };
        const auto   is_retraction   = [](const Move &move) { return move.direction() == Direction::Retract; };
        const bool   retracts        = std::any_of(m_travel.begin(), m_travel.end(), is_retraction);
        const bool   unretracts      = std::any_of(m_travel.begin(), m_travel.end(), is_unretraction);
        const bool   time_retract    = retracts && m_retraction.retract_time > 0. && m_retraction.wipe_length > min_length;
        const bool   time_unretract  = unretracts && m_retraction.unretract_time > 0. && m_retraction.unretract_length > min_length;
        if (!time_retract && !time_unretract)
            return;

        const double line_length = path_length(m_line);
        const double next_length = path_length(m_next_line);
        const double travel      = path_length(m_travel);

        double begin = 0.;
        if (time_retract)
            // It ends no earlier than the line: apply_offsets() made that end where the retraction does.
            begin = std::max(m_retraction.retract_begin(line_length, m_line_unretracted), -m_retraction.wipe_length);
        else if (retracts) {
            // The unretraction has to follow the retraction, which stays where it is.
            double position = 0.;
            for (const Move &move : m_travel) {
                position += move.length;
                if (is_retraction(move))
                    begin = position;
            }
        }
        // Where the nozzle leaves the height of the line behind the retraction and reaches that of the next line.
        double leaves_level = travel, reaches_level = 0., position = 0.;
        for (const Move &move : m_travel) {
            const bool level = std::abs(move.to[2] - move.from[2]) < min_length;
            if (!level)
                leaves_level = std::min(leaves_level, position);
            position += move.length;
            if (!level)
                reaches_level = position;
        }

        const double retract_length   = time_retract ? m_retraction.wipe_length : 0.;
        const double unretract_length = time_unretract ? m_retraction.unretract_length : 0.;
        const double wanted           = retract_length + unretract_length;
        const double last             = time_unretract ? travel + m_retraction.unretract_limit(next_length) : travel;
        // Too little room shortens both windows alike.
        const double room = last - begin;
        if (room <= snap_length)
            return;

        Window retraction, unretraction;
        if (time_retract) {
            retraction = {begin, std::min(begin + retract_length * std::min(1., room / wanted), travel)};
            if (std::abs(retraction.end - leaves_level) < level_snap)
                retraction.end = leaves_level;
        }
        if (time_unretract) {
            // It lies at the height of the line, so never in the descent, and leaves no gap to the line.
            unretraction.begin = std::max({travel + std::clamp(m_retraction.unretract_begin(next_length), -unretract_length, 0.), reaches_level,
                                           time_retract ? retraction.end : begin});
            unretraction.end   = std::min(unretraction.begin + unretract_length, last);
        }
        snap(retraction, line_length);
        snap(unretraction, line_length);
        if (retraction.valid() != time_retract || unretraction.valid() != time_unretract)
            return;
        m_next_unretracted = std::max(0., unretraction.end - travel);

        std::vector<double> positions;
        for (const Window &window : {retraction, unretraction})
            if (window.valid()) {
                positions.push_back(window.begin);
                positions.push_back(window.end);
            }
        std::sort(positions.begin(), positions.end());
        split_at(m_line, -line_length, positions);
        split_at(m_travel, 0., positions);
        split_at(m_next_line, travel, positions);

        // What the slicer retracts and unretracts, distributed evenly over the windows below.
        double retract_e = 0., unretract_e = 0.;
        for (const Move &move : m_travel)
            (move.e < 0. ? retract_e : unretract_e) += std::abs(move.e);

        // The windows replace the standing moves. A line that only sets F would interrupt a window; write() adds F where it changes.
        double start = -line_length;
        for (std::vector<Move> *moves : {&m_line, &m_travel, &m_next_line})
            moves->erase(std::remove_if(moves->begin(), moves->end(), [&](const Move &move) {
                start += move.length;
                if (!move.stands() || move.is_other())
                    return false;
                if (moves == &m_travel && ((time_retract && is_retraction(move)) || (time_unretract && is_unretraction(move))))
                    return true;
                const bool sets_only_f = !move.has_e && std::none_of(move.axis.begin(), move.axis.end(), [](bool axis) { return axis; });
                return sets_only_f && (retraction.touches(start) || unretraction.touches(start));
            }), moves->end());

        const double retract_f   = feedrate(retraction, m_retraction.retract_time);
        const double unretract_f = feedrate(unretraction, m_retraction.unretract_time);
        position                 = -line_length;
        Move        *last_retracting = nullptr, *last_unretracting = nullptr;
        for (std::vector<Move> *moves : {&m_line, &m_travel, &m_next_line})
            for (Move &move : *moves) {
                const double middle = position + move.length / 2.;
                position += move.length;
                if (move.stands())
                    continue;
                const double on_line = moves == &m_travel ? 0. : std::max(0., move.e); // the line's own filament
                if (retraction.contains(middle)) {
                    set_timed(move, -retract_e * move.length / (retraction.end - retraction.begin), retract_f);
                    if (last_retracting == nullptr)
                        move.tag_before = retract_start_tag;
                    last_retracting = &move;
                } else if (unretraction.contains(middle)) {
                    const double refill = unretract_e * move.length / (unretraction.end - unretraction.begin);
                    move.tag_before     = std::string(unretract_tag) + format_number(refill / (refill + on_line), 9);
                    set_timed(move, refill + on_line, unretract_f);
                    last_unretracting = &move;
                }
                // The rest of a wipe, and of a line behind a retraction there was too little room for, are plain travels.
                else if (time_retract && (moves == &m_travel ? is_retraction(move) : moves == &m_line && middle > retraction.end)) {
                    move.has_e = false;
                    move.e     = 0.;
                    move.rebuild();
                }
            }
        if (last_retracting != nullptr)
            last_retracting->tag_after = retract_end_tag;
        if (last_unretracting != nullptr)
            last_unretracting->tag_after = unretract_end_tag;
    }

    // Moves the ends of a window onto the end of a move next to them, which saves a tiny piece.
    void snap(Window &window, double line_length) const
    {
        if (!window.valid())
            return;
        Window snapped  = window;
        double position = -line_length;
        for (const std::vector<Move> *moves : {&m_line, &m_travel, &m_next_line})
            for (const Move &move : *moves) {
                position += move.length;
                if (std::abs(position - window.begin) < snap_length)
                    snapped.begin = position;
                if (std::abs(position - window.end) < snap_length)
                    snapped.end = position;
                if (position > window.end + snap_length)
                    break;
            }
        // A window shorter than the snap keeps its size.
        if (snapped.valid())
            window = snapped;
    }

    // mm/min that takes the window in the given milliseconds.
    double feedrate(const Window &window, double time) const
    {
        if (!window.valid())
            return 0.;
        double f = (window.end - window.begin) / time * 60000.;
        if (m_retraction.max_speed > 0.)
            f = std::min(f, m_retraction.max_speed * 60.);
        f = std::max(f, BeckhoffRetraction::min_speed * 60.);
        return std::round(f * 100.) / 100.;
    }

    static void set_timed(Move &move, double e, double f)
    {
        move.has_e = true;
        move.e     = e;
        move.f     = f;
        move.rebuild();
    }
    void write(const std::vector<Move> &moves)
    {
        for (const Move &move : moves)
            write(move);
    }

    void write_tag(std::string_view tag)
    {
        m_out += ';';
        m_out += tag;
        m_out += '\n';
    }

    void write(const Move &move)
    {
        if (!move.tag_before.empty())
            write_tag(move.tag_before);
        if (move.is_other())
            write_other(move.line);
        else
            write_move(move);
        if (!move.tag_after.empty())
            write_tag(move.tag_after);
    }

    // Any line but a move. Its place in the output decides from where on it applies there.
    void write_other(const std::string &line)
    {
        const std::vector<Token> tokens = tokenize(std::string_view(line).substr(0, line.find_first_of(";\r")));
        double                   e      = 0;
        if (!tokens.empty()) {
            if (tokens.front().view == "M82")
                m_write_absolute = true;
            else if (tokens.front().view == "M83")
                m_write_absolute = false;
            else if (tokens.front().view == "G92" && find_axis_token(tokens, 'E', e) >= 0)
                m_e_written = e;
        }
        m_out += line;
        m_out += '\n';
    }

    void write_move(const Move &move)
    {
        m_e_written += move.e;
        if (move.is_piece()) {
            static constexpr char names[] = {'X', 'Y', 'Z'};
            m_out += move.command;
            for (size_t i = 0; i < 3; ++i)
                if (move.axis[i])
                    m_out += std::string(" ") + names[i] + format_number(move.to[i]);
            if (move.is_arc())
                m_out += " I" + format_number(move.center[0] - move.from[0]) + " J" + format_number(move.center[1] - move.from[1]);
            if (move.has_e)
                m_out += " " + e_word(move);
            if (!m_f_written || *m_f_written != move.f)
                m_out += " F" + format_number(move.f);
        } else {
            const bool        adds_f = !move.has_f && m_f_written && *m_f_written != move.f;
            // An absolute E also differs from the input behind a line that an offset made longer or shorter.
            const bool        new_e  = move.has_e && (move.e != move.input_e || (m_write_absolute && std::abs(m_e_written - move.input_word) > 1e-6));
            const size_t      comment = move.line.find(';');
            const std::string code    = move.line.substr(0, comment);
            if (!adds_f && !new_e)
                m_out += move.line;
            else {
                const std::vector<Token> tokens = tokenize(std::string_view(code).substr(0, code.find('\r')));
                double                   value  = 0;
                const int                ei     = find_axis_token(tokens, 'E', value);
                for (size_t i = 0; i < tokens.size(); ++i) {
                    if (i > 0)
                        m_out += ' ';
                    if (new_e && int(i) == ei)
                        m_out += e_word(move);
                    else
                        m_out += tokens[i].view;
                }
                if (adds_f)
                    m_out += " F" + format_number(move.f);
                if (comment != std::string::npos)
                    m_out += " " + move.line.substr(comment);
            }
        }
        // A move before the first F word leaves the feedrate open.
        if (move.is_piece() || move.has_f || m_f_written)
            m_f_written = move.f;
        m_out += '\n';
    }

    // Enough decimals that every piece of a line keeps its direction.
    std::string e_word(const Move &move) const { return "E" + format_number(m_write_absolute ? m_e_written : move.e, 8); }

    const BeckhoffRetraction m_retraction;
    std::string              m_out;
    std::string              m_incomplete; // the end of the input so far, without its line end

    // Input
    bool                  m_absolute { true };
    double                m_last_e { 0 };
    double                m_f { default_feedrate };
    std::array<double, 3> m_position { 0, 0, 0 };
    bool                  m_untouched { false }; // in custom G-code or the prime tower
    bool                  m_tool_change { false };
    std::pair<LineOffset, double> m_next_offset { LineOffset::None, 0. }; // of the next move, with its cut

    // Collected moves and the other lines between them: line, travel after it, line after that
    std::vector<Move> m_line;
    std::vector<Move> m_travel;
    std::vector<Move> m_next_line;
    bool              m_in_travel { true };

    // How much of the start of m_line and m_next_line an unretraction took, in mm
    double            m_line_unretracted { 0 };
    double            m_next_unretracted { 0 };

    // Output
    bool                  m_write_absolute { true };
    double                m_e_written { 0 };
    std::optional<double> m_f_written;
};

BeckhoffRetractionFilter::BeckhoffRetractionFilter(const BeckhoffRetraction &retraction) : m_impl(std::make_unique<Impl>(retraction)) {}
BeckhoffRetractionFilter::~BeckhoffRetractionFilter() = default;

std::string BeckhoffRetractionFilter::process(std::string_view gcode) { return m_impl->process(gcode); }
std::string BeckhoffRetractionFilter::flush() { return m_impl->flush(); }

std::string BeckhoffRetractionFilter::offset_tag(LineOffset offset, double cut)
{
    std::string tag = ";" + std::string(offset_tag_start) + std::string(offset_names[size_t(offset)]);
    if (offset == LineOffset::CutEnd || offset == LineOffset::CutStart)
        tag += ":" + format_number(cut);
    return tag + "\n";
}

std::string BeckhoffRetractionFilter::tool_change_tag()
{
    return ";" + std::string(offset_tag_start) + std::string(tool_change_name) + "\n";
}

double BeckhoffRetraction::wipe_distance() const
{
    return retract_time > 0. ? std::max(0., wipe_length + std::min(0., retract_offset)) : 0.;
}

double BeckhoffRetraction::retract_begin(double line_length, double unretracted) const
{
    return std::max(std::min(0., retract_offset), -std::max(0., std::min(line_length / 2., line_length - unretracted)));
}

double BeckhoffRetraction::unretract_limit(double line_length) const
{
    const double retracted_end = retract_time > 0. ? std::max(0., -retract_offset) : 0.;
    return std::max(line_length - retracted_end, line_length / 2.);
}

double BeckhoffRetraction::unretract_begin(double line_length) const
{
    return std::min(unretract_offset, unretract_limit(line_length) - unretract_length);
}

BeckhoffRetraction BeckhoffRetraction::from_config(const ConfigBase &config)
{
    const auto value = [&config](const char *key) {
        const auto *option = config.option<ConfigOptionFloat>(key);
        return option != nullptr ? option->value : 0.;
    };
    BeckhoffRetraction retraction;
    retraction.retract_time     = value("beckhoff_retract_time");
    retraction.wipe_length      = value("beckhoff_wipe_length");
    retraction.retract_offset   = value("beckhoff_retract_offset");
    retraction.unretract_time   = value("beckhoff_unretract_time");
    retraction.unretract_length = value("beckhoff_unretract_length");
    retraction.unretract_offset = value("beckhoff_unretract_offset");
    if (const auto *speed = config.option<ConfigOptionFloatsNullable>("travel_speed"); speed != nullptr && !speed->values.empty())
        retraction.max_speed = speed->get_at(0);
    return retraction;
}

void BeckhoffRetraction::replace_retraction_options(DynamicPrintConfig &config)
{
    const auto *flavor = config.option<ConfigOptionEnum<GCodeFlavor>>("gcode_flavor");
    if (flavor == nullptr || flavor->value != gcfBeckhoffcode)
        return;
    const BeckhoffRetraction retraction = from_config(config);
    for (const auto &[key, value] : std::initializer_list<std::pair<const char *, double>> {
             {"retraction_length", amount}, {"retract_restart_extra", 0.}, {"retraction_speed", standing_speed},
             {"deretraction_speed", standing_speed}, {"wipe_distance", retraction.wipe_distance()}, {"retract_before_wipe", 0.},
             {"retract_after_wipe", 0.}}) {
        if (auto *option = dynamic_cast<ConfigOptionVector<double> *>(config.option(key)); option != nullptr)
            std::fill(option->values.begin(), option->values.end(), value);
        if (auto *override_option = dynamic_cast<ConfigOptionFloatsNullable *>(config.option(std::string("filament_") + key)); override_option != nullptr)
            std::fill(override_option->values.begin(), override_option->values.end(), ConfigOptionFloatsNullable::nil_value());
        else if (auto *override_percent = dynamic_cast<ConfigOptionPercentsNullable *>(config.option(std::string("filament_") + key)); override_percent != nullptr)
            std::fill(override_percent->values.begin(), override_percent->values.end(), ConfigOptionPercentsNullable::nil_value());
    }
    // A retraction that moves always follows the printed line, one that stands still does not wipe.
    if (auto *wipe = config.option<ConfigOptionBools>("wipe"); wipe != nullptr)
        std::fill(wipe->values.begin(), wipe->values.end(), retraction.retract_time > 0.);
    if (auto *wipe = config.option<ConfigOptionBoolsNullable>("filament_wipe"); wipe != nullptr)
        std::fill(wipe->values.begin(), wipe->values.end(), ConfigOptionBoolsNullable::nil_value());
    // Firmware retraction has no word in Beckhoffcode.
    if (auto *firmware = config.option<ConfigOptionBool>("use_firmware_retraction"); firmware != nullptr)
        firmware->value = false;
}

} // namespace Slic3r
