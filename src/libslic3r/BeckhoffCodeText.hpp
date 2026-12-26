#pragma once

#include <algorithm>
#include <charconv>
#include <cstddef>
#include <cstdio>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

// Reading and writing the words of a G-code line, shared by the Beckhoffcode export and the Beckhoff retraction.
namespace Slic3r { namespace BeckhoffCodeText {

// The feedrate of a move before the first F word.
constexpr double default_feedrate = 1000.;

// Locale independent number formatting: at most `decimals` decimals, trailing zeros and a trailing point removed.
inline std::string format_number(double value, int decimals = 5)
{
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.*f", decimals, value);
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

inline bool parse_number(std::string_view text, double &value)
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
    size_t           begin;
    size_t           end;
    std::string_view view;
};

// Splits at blanks / tabs.
inline std::vector<Token> tokenize(std::string_view line)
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
        tokens.push_back({start, i, line.substr(start, i - start)});
    }
    return tokens;
}

// Index of the first token "<letter><number>" (after the command word), -1 if none.
inline int find_axis_token(const std::vector<Token> &tokens, char letter, double &value)
{
    for (size_t i = 1; i < tokens.size(); ++i)
        if (tokens[i].view.size() > 1 && tokens[i].view[0] == letter && parse_number(tokens[i].view.substr(1), value))
            return int(i);
    return -1;
}

// "G1", "G2" or "G3" for the command word of a move, whatever its spelling, empty for any other.
inline std::string move_command(std::string_view word)
{
    if (word.size() < 2 || word.size() > 3 || (word[0] != 'G' && word[0] != 'g') || (word.size() == 3 && word[1] != '0'))
        return {};
    switch (word.back()) {
    case '0':
    case '1': return "G1";
    case '2': return "G2";
    case '3': return "G3";
    default: return {};
    }
}

}} // namespace Slic3r::BeckhoffCodeText
