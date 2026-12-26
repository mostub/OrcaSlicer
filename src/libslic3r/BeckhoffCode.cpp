#include "BeckhoffCode.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <istream>
#include <ostream>
#include <string>
#include <string_view>
#include <vector>

#include <boost/filesystem.hpp>
#include <boost/nowide/fstream.hpp>

#include "BeckhoffCodeText.hpp"
#include "Exception.hpp"

namespace Slic3r {

using namespace BeckhoffCodeText;

namespace {

constexpr double e_step    = 0.00001;
constexpr double e_epsilon = 1e-9;

class Converter
{
public:
    // Returns the output line of the input line, empty if there is none.
    std::string convert(std::string_view line)
    {
        line = line.substr(0, line.find(';'));
        const std::vector<Token> tokens = tokenize(line);
        if (tokens.empty())
            return {};
        const std::string command = move_command(tokens.front().view);
        if (command.empty()) {
            process_state(tokens);
            return {};
        }

        std::string result = command;
        double      value = 0, e = 0;
        const int   ei    = find_axis_token(tokens, 'E', e);
        // Every numeric word is written the same way ("Z.6" -> "Z0.6", "Y1.0" -> "Y1"), E gets the value of the direction counter.
        for (size_t i = 1; i < tokens.size(); ++i) {
            result += ' ';
            const std::string_view word   = tokens[i].view;
            const char             letter = char(std::toupper(static_cast<unsigned char>(word[0])));
            if (int(i) == ei)
                result += "E" + format_number(next_e_value(e));
            else if (word.size() > 1 && std::string_view("XYZFIJKR").find(letter) != std::string_view::npos && parse_number(word.substr(1), value))
                result += std::string(1, letter) + format_number(value);
            else
                result += std::string(word);
        }
        if (m_first_move && find_axis_token(tokens, 'F', value) < 0)
            result += " F" + format_number(default_feedrate);
        m_first_move = false;
        return result;
    }

private:
    void process_state(const std::vector<Token> &tokens)
    {
        std::string command(tokens.front().view);
        std::transform(command.begin(), command.end(), command.begin(), [](unsigned char c) { return char(std::toupper(c)); });
        double e = 0;
        if (command == "M82")
            m_absolute = true;
        else if (command == "M83")
            m_absolute = false;
        else if (command == "G92" && find_axis_token(tokens, 'E', e) >= 0)
            m_last_e = e;
    }

    // Output value of the E word: only the direction of the change counts.
    double next_e_value(double e)
    {
        const double delta = m_absolute ? e - m_last_e : e;
        if (m_absolute)
            m_last_e = e;
        if (std::abs(delta) >= e_epsilon)
            m_e += delta > 0 ? e_step : -e_step;
        return m_e;
    }

    bool   m_absolute { true };
    double m_last_e { 0 };
    bool   m_first_move { true };
    double m_e { 0 };
};

} // namespace

void beckhoff_code_convert(std::istream &in, std::ostream &out, std::vector<size_t> *line_map)
{
    out << "G90\nM82\n";
    size_t lines_out = 2;
    if (line_map)
        line_map->clear();
    Converter   converter;
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        if (const std::string converted = converter.convert(line); !converted.empty()) {
            out << converted << '\n';
            ++lines_out;
        }
        if (line_map)
            line_map->push_back(lines_out);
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
