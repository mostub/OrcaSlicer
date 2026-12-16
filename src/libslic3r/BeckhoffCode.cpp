#include "BeckhoffCode.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <istream>
#include <ostream>
#include <string>
#include <string_view>
#include <vector>

#include <boost/filesystem.hpp>
#include <boost/nowide/fstream.hpp>

#include "Exception.hpp"

namespace Slic3r {

namespace {

constexpr double e_step         = 0.00001;
constexpr double e_epsilon      = 1e-9;
constexpr const char *f_default = "F1000";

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

class Converter
{
public:
    // Returns true if an output line was written.
    bool process(const std::string &raw, std::ostream &out)
    {
        std::string line = raw;
        if (auto pos = line.find(';'); pos != std::string::npos)
            line.erase(pos);
        std::vector<Token> tokens = tokenize(line);
        if (tokens.empty())
            return false;
        // Trim the line to its first and last token.
        line = line.substr(tokens.front().begin, tokens.back().end - tokens.front().begin);
        const size_t shift = tokens.front().begin;
        for (Token &t : tokens) {
            t.begin -= shift;
            t.end -= shift;
            t.view = std::string_view(line).substr(t.begin, t.end - t.begin);
        }

        std::string command(tokens.front().view);
        std::transform(command.begin(), command.end(), command.begin(), [](unsigned char c) { return char(std::toupper(c)); });

        if (command == "M82") {
            m_absolute = true;
            return false;
        }
        if (command == "M83") {
            m_absolute = false;
            return false;
        }
        if (command == "G92") {
            double e = 0;
            if (find_axis_token(tokens, 'E', e) >= 0)
                m_last_e = e;
            return false;
        }

        std::string normalized;
        if (command == "G0" || command == "G00" || command == "G01" || command == "G1")
            normalized = "G1";
        else if (command == "G2" || command == "G02")
            normalized = "G2";
        else if (command == "G3" || command == "G03")
            normalized = "G3";
        else
            return false; // everything else is dropped

        // Rebuild the line from its tokens: every numeric word is written the same way
        // (5 decimals at most, "Z.6" -> "Z0.6", "Y1.0" -> "Y1"), E gets the direction counter value.
        double      e    = 0;
        const int   ei   = find_axis_token(tokens, 'E', e);
        std::string result = normalized;
        for (size_t i = 1; i < tokens.size(); ++i) {
            result += ' ';
            const std::string_view word = tokens[i].view;
            double                 value = 0;
            const char             letter = char(std::toupper(static_cast<unsigned char>(word[0])));
            if (int(i) == ei)
                result += "E" + format_number(next_e_value(e));
            else if (word.size() > 1 && std::string_view("XYZFIJKR").find(letter) != std::string_view::npos &&
                     parse_number(word.substr(1), value))
                result += std::string(1, letter) + format_number(value);
            else
                result += std::string(word);
        }

        double f = 0;
        if (find_axis_token(tokens, 'F', f) >= 0)
            m_f_seen = true;
        else if (!m_f_seen) {
            result += std::string(" ") + f_default;
            m_f_seen = true;
        }
        out << result << '\n';
        return true;
    }

private:
    // Output value for one input E value: only the direction of the change counts.
    double next_e_value(double e)
    {
        double delta;
        if (m_absolute) {
            delta    = e - m_last_e;
            m_last_e = e;
        } else
            delta = e;

        if (std::abs(delta) < e_epsilon)
            return m_has_out ? m_out : 0.0;
        if (!m_has_out)
            m_out = delta > 0 ? e_step : -e_step;
        else
            m_out += delta > 0 ? e_step : -e_step;
        m_has_out = true;
        return m_out;
    }

    bool   m_absolute = true;
    double m_last_e   = 0.0;
    double m_out      = 0.0;
    bool   m_has_out  = false;
    bool   m_f_seen   = false;
};

} // namespace

void beckhoff_code_convert(std::istream &in, std::ostream &out, std::vector<size_t> *line_map)
{
    out << "G90\nM82\n";
    size_t out_lines = 2;
    Converter   converter;
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        if (converter.process(line, out))
            ++out_lines;
        if (line_map)
            line_map->push_back(out_lines);
    }
    out << "M30\n";
}

void beckhoff_code_convert_file(const std::string &path)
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
            beckhoff_code_convert(in, out);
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
