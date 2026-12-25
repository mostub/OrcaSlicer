#include "BeckhoffCode.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <istream>
#include <iterator>
#include <optional>
#include <ostream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <boost/filesystem.hpp>
#include <boost/nowide/fstream.hpp>

#include "Config.hpp"
#include "Exception.hpp"

namespace Slic3r {

namespace {

constexpr double e_step         = 0.00001;
constexpr double e_epsilon      = 1e-9;
constexpr double f_default      = 1000.;

// Locale independent number formatting: 5 decimals, trailing zeros and a trailing point removed.
std::string format_number(double value)
{
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.5f", value);
    std::string text(buf);
    // snprintf honours the C locale; make sure the decimal separator is a point.
    std::replace(text.begin(), text.end(), ',', '.');
    while (!text.empty() && text.back() == '0')
        text.pop_back();
    if (!text.empty() && text.back() == '.')
        text.pop_back();
    if (text.empty() || text == "-0")
        return "0";
    return text;
}

bool parse_number(std::string_view text, double &value)
{
    if (text.empty())
        return false;
    const char *first = text.data();
    const char *last  = text.data() + text.size();
    auto        res   = std::from_chars(first, last, value);
    return res.ec == std::errc() && res.ptr == last;
}

struct Token
{
    size_t      begin;
    size_t      end;
    std::string_view view;
};

// Splits at blanks / tabs.
std::vector<Token> tokenize(const std::string &line)
{
    std::vector<Token> tokens;
    size_t             i = 0;
    while (i < line.size()) {
        while (i < line.size() && (line[i] == ' ' || line[i] == '\t'))
            ++i;
        if (i >= line.size())
            break;
        size_t start = i;
        while (i < line.size() && line[i] != ' ' && line[i] != '\t')
            ++i;
        tokens.push_back({start, i, std::string_view(line).substr(start, i - start)});
    }
    return tokens;
}

// Index of the first token "E<number>" (after the command word), -1 if none.
int find_axis_token(const std::vector<Token> &tokens, char letter, double &value)
{
    for (size_t i = 1; i < tokens.size(); ++i)
        if (tokens[i].view.size() > 1 && tokens[i].view[0] == letter && parse_number(tokens[i].view.substr(1), value))
            return int(i);
    return -1;
}

constexpr double pi          = 3.14159265358979323846;
constexpr double min_length  = 1e-6;  // mm, a shorter move stands still
constexpr double snap_length = 0.002; // mm, a split this close to the end of a move is made at that end

// What a move does along the path the nozzle takes.
enum class Direction { None, Extrude, Retract };

// One G1 / G2 / G3 of the output.
struct Move
{
    std::string           line;        // cleaned input line; empty for a piece of a divided move
    std::string           command;     // G1, G2 or G3
    size_t                source { 0 }; // 0-based input line
    std::array<double, 3> from { 0, 0, 0 };
    std::array<double, 3> to { 0, 0, 0 };
    std::array<bool, 3>   axis { false, false, false }; // axis words of the move
    std::array<double, 2> center { 0, 0 };              // arcs only
    double                sweep { 0 };                  // arcs only, radians, counter clockwise is positive
    double                length { 0 };                 // mm of the XYZ path
    double                f { 0 };                      // feedrate that applies to the move
    bool                  has_e { false };
    Direction             direction { Direction::None };
    bool                  wipe { false };               // between the wipe tags

    bool is_arc() const { return command != "G1"; }
    bool stands() const { return length <= min_length; }
    // A piece or a move that lost its own E or F word is written from its values.
    void rebuild() { line.clear(); }

    bool moves_xy() const { return axis[0] || axis[1]; }

    void update_length()
    {
        const double flat = is_arc() ? std::hypot(from[0] - center[0], from[1] - center[1]) * std::abs(sweep) :
                                       std::hypot(to[0] - from[0], to[1] - from[1]);
        length = std::hypot(flat, to[2] - from[2]);
    }

    void reverse()
    {
        std::swap(from, to);
        sweep = -sweep;
        if (is_arc())
            command = command == "G2" ? "G3" : "G2";
        rebuild();
    }

    // Length up to the point of the move nearest to p, in XY.
    double nearest(const std::array<double, 3> &p) const
    {
        double t = 0.;
        if (is_arc()) {
            const double turn = sweep > 0. ? 1. : -1.;
            double       angle = (std::atan2(p[1] - center[1], p[0] - center[0]) - std::atan2(from[1] - center[1], from[0] - center[0])) * turn;
            while (angle < 0.)
                angle += 2. * pi;
            t = angle / std::abs(sweep);
            if (t > 1.) // outside the arc: the nearer end
                t = std::hypot(p[0] - from[0], p[1] - from[1]) < std::hypot(p[0] - to[0], p[1] - to[1]) ? 0. : 1.;
        } else {
            const double dx = to[0] - from[0], dy = to[1] - from[1];
            t = std::clamp(((p[0] - from[0]) * dx + (p[1] - from[1]) * dy) / (dx * dx + dy * dy), 0., 1.);
        }
        return t * length;
    }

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

double distance_xy(const std::array<double, 3> &a, const std::array<double, 3> &b) { return std::hypot(a[0] - b[0], a[1] - b[1]); }

// The part of the moves between two lengths.
std::vector<Move> slice(std::vector<Move> moves, double begin, double end)
{
    split_at(moves, 0., {begin, end});
    std::vector<Move> result;
    double            position = 0.;
    for (Move &move : moves) {
        const double middle = position + move.length / 2.;
        position += move.length;
        if (!move.stands() && middle > begin && middle < end)
            result.push_back(std::move(move));
    }
    return result;
}

class Converter
{
public:
    Converter(std::ostream &out, std::vector<size_t> *line_map, const BeckhoffRetraction &retraction)
        : m_out(out), m_line_map(line_map), m_retraction(retraction), m_timed(retraction.enabled())
    {}

    void process(const std::string &raw)
    {
        const size_t source = m_lines_in++;
        if (m_line_map)
            m_line_map->push_back(0);
        std::string line = raw;
        if (auto pos = line.find(';'); pos != std::string::npos) {
            if (m_timed && line.find_first_not_of(" \t") == pos)
                process_comment(std::string_view(line).substr(pos + 1));
            line.erase(pos);
        }
        std::vector<Token> tokens = tokenize(line);
        if (tokens.empty())
            return;
        // Trim the line to its first and last token.
        line = line.substr(tokens.front().begin, tokens.back().end - tokens.front().begin);
        tokens = tokenize(line);

        std::string command(tokens.front().view);
        std::transform(command.begin(), command.end(), command.begin(), [](unsigned char c) { return char(std::toupper(c)); });

        if (command == "M82") {
            m_absolute = true;
            return;
        }
        if (command == "M83") {
            m_absolute = false;
            return;
        }
        if (command == "G92") {
            double e = 0;
            if (find_axis_token(tokens, 'E', e) >= 0)
                m_last_e = e;
            return;
        }
        if (m_timed && command.size() > 1 && command[0] == 'T' && std::isdigit(static_cast<unsigned char>(command[1]))) {
            m_tool_change = true;
            return;
        }

        std::string normalized;
        if (command == "G0" || command == "G00" || command == "G01" || command == "G1")
            normalized = "G1";
        else if (command == "G2" || command == "G02")
            normalized = "G2";
        else if (command == "G3" || command == "G03")
            normalized = "G3";
        else
            return; // everything else is dropped

        Move move = parse_move(tokens, std::move(normalized));
        move.source = source;
        move.wipe   = m_wiping;
        move.line   = std::move(line);
        if (!m_timed || m_untouched)
            write(move);
        else
            add(std::move(move));
    }

    void finish()
    {
        flush();
        if (m_line_map) {
            size_t written = header_lines;
            for (size_t &lines : *m_line_map)
                lines = written += lines;
        }
    }

    static constexpr size_t header_lines = 2; // G90, M82

private:
    // Custom G-code and the prime tower keep their standing retractions.
    void process_comment(std::string_view comment)
    {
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
        else if (comment == "WIPE_START" || comment == " WIPE_START")
            m_wiping = true;
        else if (comment == "WIPE_END" || comment == " WIPE_END")
            m_wiping = false;
    }

    void set_untouched(bool untouched)
    {
        if (untouched && !m_untouched)
            flush();
        m_untouched = untouched;
    }

    Move parse_move(const std::vector<Token> &tokens, std::string command)
    {
        Move move;
        move.command = std::move(command);
        double e     = 0;
        move.has_e   = find_axis_token(tokens, 'E', e) >= 0;
        if (move.has_e) {
            const double delta = m_absolute ? e - m_last_e : e;
            if (m_absolute)
                m_last_e = e;
            if (std::abs(delta) >= e_epsilon)
                move.direction = delta > 0 ? Direction::Extrude : Direction::Retract;
        }
        double f = 0;
        if (find_axis_token(tokens, 'F', f) >= 0)
            m_f = f;
        move.f    = m_f;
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
        move.length = std::hypot(flat, dz);
        return move;
    }

    // Collects a line, the travel after it and the next line; the travel is written once the next line is complete, since
    // the unretraction may reach into that line.
    void add(Move move)
    {
        const bool extrudes = move.direction == Direction::Extrude;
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
        } else if (move.direction == Direction::Retract || (!move.has_e && !move.stands())) {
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
    void flush()
    {
        finish_travel();
        write(m_next_line);
        m_next_line.clear();
        m_in_travel = true;
    }

    // Moves the retraction and unretraction of the collected travel into their windows and writes it with the line before.
    void finish_travel()
    {
        if (!m_tool_change)
            place_windows();
        m_tool_change = false;
        write(m_line);
        write(m_travel);
        m_line.clear();
        m_travel.clear();
    }

    void place_windows()
    {
        const auto   is_unretraction = [](const Move &move) { return move.direction == Direction::Extrude; };
        const auto   is_retraction   = [](const Move &move) { return move.direction == Direction::Retract; };
        const bool   retracts        = std::any_of(m_travel.begin(), m_travel.end(), is_retraction);
        const bool   unretracts      = std::any_of(m_travel.begin(), m_travel.end(), is_unretraction);
        const bool   time_retract    = retracts && m_retraction.retract_time > 0. && m_retraction.wipe_length > min_length;
        const bool   time_unretract  = unretracts && m_retraction.unretract_time > 0. && m_retraction.unretract_length > min_length;
        if (!time_retract && !time_unretract)
            return;
        if (time_retract)
            resize_wipe();

        const double line_length = path_length(m_line);
        const double travel      = path_length(m_travel);
        // At most half a line goes to a window, so that neither window eats a short line whole nor meets the other one there.
        const double first = -line_length / 2.;
        const double last  = travel + path_length(m_next_line) / 2.;

        double begin = 0., end = travel;
        double retract_length = 0., unretract_length = 0.;
        if (time_retract) {
            begin          = std::max(m_retraction.retract_offset, first);
            retract_length = m_retraction.wipe_length;
        } else if (retracts) {
            // The unretraction has to follow the retraction, which stays where it is.
            double position = 0.;
            for (const Move &move : m_travel) {
                position += move.length;
                if (is_retraction(move))
                    begin = position;
            }
        }
        if (time_unretract) {
            end              = std::min(travel + m_retraction.unretract_offset, last);
            unretract_length = m_retraction.unretract_length;
        }
        // Too little room: first give up the parts of the offsets that lie in the travel, then shorten both windows alike.
        const double wanted = retract_length + unretract_length;
        if (time_retract && end - begin < wanted && begin > 0.)
            begin = std::max(0., end - wanted);
        if (time_unretract && end - begin < wanted && end < travel)
            end = std::min(travel, begin + wanted);
        const double room = end - begin;
        if (room <= snap_length)
            return;
        const double share = std::min(1., room / wanted);

        Window retraction, unretraction;
        if (time_retract)
            retraction = {begin, begin + retract_length * share};
        if (time_unretract)
            unretraction = {end - unretract_length * share, end};
        snap(retraction, line_length);
        snap(unretraction, line_length);
        if (retraction.valid() != time_retract || unretraction.valid() != time_unretract)
            return;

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

        // The windows replace the standing moves. A line that only sets F would interrupt a window; write() adds F where it changes.
        double start = -line_length;
        for (std::vector<Move> *moves : {&m_line, &m_travel, &m_next_line})
            moves->erase(std::remove_if(moves->begin(), moves->end(), [&](const Move &move) {
                start += move.length;
                if (!move.stands())
                    return false;
                if (moves == &m_travel && ((time_retract && is_retraction(move)) || (time_unretract && is_unretraction(move))))
                    return true;
                const bool sets_only_f = !move.has_e && std::none_of(move.axis.begin(), move.axis.end(), [](bool axis) { return axis; });
                return sets_only_f && (retraction.touches(start) || unretraction.touches(start));
            }), moves->end());

        const double retract_f   = feedrate(retraction, m_retraction.retract_time);
        const double unretract_f = feedrate(unretraction, m_retraction.unretract_time);
        double       position    = -line_length;
        for (std::vector<Move> *moves : {&m_line, &m_travel, &m_next_line})
            for (Move &move : *moves) {
                const double middle = position + move.length / 2.;
                position += move.length;
                if (move.stands())
                    continue;
                if (retraction.contains(middle))
                    set_timed(move, Direction::Retract, retract_f);
                else if (unretraction.contains(middle))
                    set_timed(move, Direction::Extrude, unretract_f);
                // The rest of a wipe and of a line whose end the retraction began before is a plain travel.
                else if (time_retract && (moves == &m_travel ? is_retraction(move) : moves == &m_line && middle > retraction.end)) {
                    move.has_e     = false;
                    move.direction = Direction::None;
                    move.rebuild();
                }
            }
    }

    // Gives the wipe the wipe length, whatever the wipe distance of the G-code is. A longer wipe is cut. A shorter one goes on
    // over the line the way it went: back over an open line, on over the start of a loop.
    void resize_wipe()
    {
        const auto is_wipe = [](const Move &move) { return move.wipe && !move.stands(); };
        const auto first   = std::find_if(m_travel.begin(), m_travel.end(), is_wipe);
        const auto last    = std::find_if_not(first, m_travel.end(), is_wipe);
        if (first == last || std::any_of(first, last, [](const Move &move) { return move.is_arc(); }))
            return;
        // The travel starts where the wipe ends. The Z-hop between them keeps its shape.
        const auto is_travel = [](const Move &move) { return move.moves_xy() && !move.stands(); };
        auto       travel    = std::find_if(last, m_travel.end(), [&](const Move &move) { return is_travel(move) && move.to[2] <= move.from[2] + min_length; });
        if (travel == m_travel.end())
            for (auto it = last; it != m_travel.end(); ++it)
                if (is_travel(*it))
                    travel = it;
        if (travel == m_travel.end() || travel->is_arc())
            return;

        const std::array<double, 3> old_end = std::prev(last)->to;
        std::vector<Move>           wipe(first, last);
        const double                length = path_length(wipe);
        if (length < m_retraction.wipe_length)
            extend_wipe(wipe, length);
        wipe = slice(std::move(wipe), 0., m_retraction.wipe_length);
        const std::array<double, 3> end = wipe.back().to;

        // A sloped Z-hop heads for the end of the travel, also from the new start.
        std::vector<Move *> hop;
        for (auto it = last; it != travel; ++it)
            if (is_travel(*it))
                hop.push_back(&*it);
        const double to_target = distance_xy(end, travel->to);
        const bool   slope     = hop.size() == 1 && !hop.front()->is_arc() && to_target > min_length &&
                           hop.front()->nearest(travel->to) > hop.front()->length - min_length &&
                           std::abs(distance_xy(old_end, hop.front()->to) + distance_xy(hop.front()->to, travel->to) -
                                    distance_xy(old_end, travel->to)) < snap_length;
        std::array<double, 2> shift = {end[0] - old_end[0], end[1] - old_end[1]};
        for (auto it = last; it != travel; ++it) {
            const std::array<double, 2> start_shift = shift;
            if (slope && &*it == hop.front()) {
                const double share = std::min(1., distance_xy(it->from, it->to) / to_target);
                for (size_t i = 0; i < 2; ++i)
                    shift[i] = end[i] + (travel->to[i] - end[i]) * share - it->to[i];
            }
            for (size_t i = 0; i < 2; ++i) {
                it->from[i] += start_shift[i];
                it->to[i] += shift[i];
                it->center[i] += start_shift[i];
            }
            if (it->moves_xy()) {
                it->axis[0] = it->axis[1] = true;
                it->rebuild();
            }
            it->update_length();
        }
        for (size_t i = 0; i < 2; ++i)
            travel->from[i] += shift[i];
        if (!(travel->axis[0] && travel->axis[1])) {
            travel->axis[0] = travel->axis[1] = true;
            travel->rebuild();
        }
        travel->update_length();

        const auto at = m_travel.erase(first, last);
        m_travel.insert(at, std::make_move_iterator(wipe.begin()), std::make_move_iterator(wipe.end()));
    }

    void extend_wipe(std::vector<Move> &wipe, double length) const
    {
        constexpr double tolerance = 0.02; // mm, the coordinates of the G-code are rounded
        const Move       last      = wipe.back();
        const double     missing   = m_retraction.wipe_length - length + tolerance; // the caller cuts the rest

        std::vector<Move> line;
        for (Move move : m_line) {
            // The wipe is level, also after a line that climbs.
            move.from[2] = move.to[2] = last.to[2];
            move.axis                 = {true, true, false};
            move.update_length();
            move.rebuild();
            if (move.direction == Direction::Extrude && !move.stands())
                line.push_back(std::move(move));
        }
        const double total = path_length(line);

        std::vector<Move> rest;
        const auto        back = slice(line, std::max(0., total - length), total);
        if (!back.empty() && distance_xy(back.front().from, last.to) < tolerance) {
            rest = slice(line, std::max(0., total - length - missing), total - length);
            std::reverse(rest.begin(), rest.end());
            for (Move &move : rest)
                move.reverse();
        } else if (!line.empty()) {
            // A loop: the wipe leads from its end over the seam gap to the end of its first move, and on from there.
            double position = 0., nearest = tolerance, start = -1.;
            for (const Move &move : line) {
                const double at       = move.nearest(last.to);
                const double distance = distance_xy(move.point_at(at / move.length), last.to);
                if (distance < nearest) {
                    nearest = distance;
                    start   = position + at;
                }
                position += move.length;
                if (position > length + tolerance)
                    break;
            }
            const Move &first = line.front();
            if (start >= 0.)
                rest = slice(line, start, start + missing);
            else if (wipe.size() == 1 && !first.is_arc() &&
                     std::abs(last.length + distance_xy(last.to, first.to) - distance_xy(last.from, first.to)) < min_length) {
                rest = slice(line, 0., first.length + missing);
            }
        }
        if (!rest.empty() && !rest.front().is_arc()) {
            rest.front().from = last.to;
            rest.front().update_length();
        }
        for (Move &move : rest) {
            Move &before = wipe.back();
            move.source  = last.source;
            move.wipe    = true;
            // One move where the wipe goes straight on.
            if (!move.is_arc() && !before.is_arc()) {
                Move joined = before;
                joined.to   = move.to;
                joined.axis = {true, true, false};
                joined.rebuild();
                joined.update_length();
                if (std::abs(joined.length - before.length - move.length) < min_length) {
                    before = std::move(joined);
                    continue;
                }
            }
            move.direction = last.direction;
            move.has_e     = last.has_e;
            move.f         = last.f;
            wipe.push_back(std::move(move));
        }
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

    static void set_timed(Move &move, Direction direction, double f)
    {
        move.has_e     = true;
        move.direction = direction;
        move.f         = f;
        move.rebuild();
    }

    void write(const std::vector<Move> &moves)
    {
        for (const Move &move : moves)
            write(move);
    }

    void write(const Move &move)
    {
        std::string result = move.command;
        bool        has_f  = false;
        if (move.line.empty()) {
            static constexpr char names[] = {'X', 'Y', 'Z'};
            for (size_t i = 0; i < 3; ++i)
                if (move.axis[i])
                    result += std::string(" ") + names[i] + format_number(move.to[i]);
            if (move.is_arc())
                result += " I" + format_number(move.center[0] - move.from[0]) + " J" + format_number(move.center[1] - move.from[1]);
            if (move.has_e)
                result += " E" + format_number(next_e_value(move.direction));
        } else {
            // Rebuild the line from its tokens: every numeric word is written the same way
            // (5 decimals at most, "Z.6" -> "Z0.6", "Y1.0" -> "Y1"), E gets the direction counter value.
            const std::vector<Token> tokens = tokenize(move.line);
            double                   value  = 0;
            const int                ei     = find_axis_token(tokens, 'E', value);
            has_f                           = find_axis_token(tokens, 'F', value) >= 0;
            for (size_t i = 1; i < tokens.size(); ++i) {
                result += ' ';
                const std::string_view word   = tokens[i].view;
                const char             letter = char(std::toupper(static_cast<unsigned char>(word[0])));
                if (int(i) == ei)
                    result += "E" + format_number(next_e_value(move.direction));
                else if (word.size() > 1 && std::string_view("XYZFIJKR").find(letter) != std::string_view::npos &&
                         parse_number(word.substr(1), value))
                    result += std::string(1, letter) + format_number(value);
                else
                    result += std::string(word);
            }
        }
        // The first move, and the one after a change of the speed for a window, need an F of their own.
        if (!has_f && (!m_f_written || *m_f_written != move.f))
            result += " F" + format_number(move.f);
        m_f_written = move.f;
        m_out << result << '\n';
        if (m_line_map)
            ++(*m_line_map)[move.source];
    }

    // Output value of the E word: only the direction of the change counts.
    double next_e_value(Direction direction)
    {
        if (direction == Direction::Extrude)
            m_e += e_step;
        else if (direction == Direction::Retract)
            m_e -= e_step;
        return m_e;
    }

    std::ostream             &m_out;
    std::vector<size_t>      *m_line_map;
    const BeckhoffRetraction  m_retraction;
    const bool                m_timed;

    // Input
    size_t                m_lines_in { 0 };
    bool                  m_absolute { true };
    double                m_last_e { 0 };
    double                m_f { f_default };
    std::array<double, 3> m_position { 0, 0, 0 };
    bool                  m_untouched { false }; // in custom G-code or the prime tower
    bool                  m_tool_change { false };
    bool                  m_wiping { false };

    // Collected moves: line, travel after it, line after that
    std::vector<Move> m_line;
    std::vector<Move> m_travel;
    std::vector<Move> m_next_line;
    bool              m_in_travel { true };

    // Output
    double                m_e { 0 };
    std::optional<double> m_f_written;
};

} // namespace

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

void beckhoff_code_convert(std::istream &in, std::ostream &out, std::vector<size_t> *line_map, const BeckhoffRetraction &retraction)
{
    out << "G90\nM82\n";
    if (line_map)
        line_map->clear();
    Converter   converter(out, line_map, retraction);
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        converter.process(line);
    }
    converter.finish();
    out << "M30\n";
}

void beckhoff_code_convert_file(const std::string &path, const BeckhoffRetraction &retraction)
{
    const std::string temp = path + ".beckhoff";
    try {
        {
            boost::nowide::ifstream in(path, std::ios::in | std::ios::binary);
            if (!in)
                throw Slic3r::RuntimeError("Beckhoffcode: cannot read " + path);
            boost::nowide::ofstream out(temp, std::ios::out | std::ios::binary | std::ios::trunc);
            if (!out)
                throw Slic3r::RuntimeError("Beckhoffcode: cannot write " + temp);
            beckhoff_code_convert(in, out, nullptr, retraction);
            out.flush();
            if (!out)
                throw Slic3r::RuntimeError("Beckhoffcode: write error in " + temp);
        }
        boost::filesystem::rename(temp, path);
    } catch (...) {
        boost::system::error_code ec;
        boost::filesystem::remove(temp, ec);
        throw;
    }
}

} // namespace Slic3r
