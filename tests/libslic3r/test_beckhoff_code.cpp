#include <catch2/catch_test_macros.hpp>

#include <sstream>
#include <string>

#include "libslic3r/BeckhoffCode.hpp"
#include "libslic3r/PrintConfig.hpp"

using namespace Slic3r;

static std::string convert(const std::string &gcode)
{
    std::istringstream in(gcode);
    std::ostringstream out;
    beckhoff_code_convert(in, out);
    return out.str();
}

TEST_CASE("Beckhoffcode keeps only G90, M82, G1/G2/G3 and M30", "[BeckhoffCode]")
{
    const std::string in = "M83\nG92 E0\nG1 Z0.2 F1200\nG1 X10 Y10 F3000\nG1 X20 E0.5 F1800\n"
                           "G3 X30 Y30 I5 J5 E0.4\nG1 E-0.8 F2400\nG0 X40 Y40\nG1 E0.8\nG1 X50 E0.4\nM104 S0\n";
    const std::string expected = "G90\nM82\nG1 Z0.2 F1200\nG1 X10 Y10 F3000\nG1 X20 E0.00001 F1800\n"
                                 "G3 X30 Y30 I5 J5 E0.00002\nG1 E0.00001 F2400\nG1 X40 Y40\nG1 E0.00002\nG1 X50 E0.00003\nM30\n";
    CHECK(convert(in) == expected);
}

TEST_CASE("Beckhoffcode E axis only encodes the direction", "[BeckhoffCode]")
{
    const std::string in = "M82\nG1 X1 E5.43256\nG1 X2 E6.87948\nG1 X3 E7.99543\nG1 X4 E7.65897\n";
    CHECK(convert(in) == "G90\nM82\nG1 X1 E0.00001 F1000\nG1 X2 E0.00002\nG1 X3 E0.00003\nG1 X4 E0.00002\nM30\n");
}

TEST_CASE("Beckhoffcode drops comments, empty lines and CRLF, G92 keeps the output counter", "[BeckhoffCode]")
{
    const std::string in = "; comment\r\nM82\r\nG92 E0\r\nG1 X1 E1 ; x\r\nG92 E0\r\nG1 X2 E1\r\nG1 X3 E1\r\nG1 X4 E-.5\r\n\r\nG28\r\n";
    CHECK(convert(in) == "G90\nM82\nG1 X1 E0.00001 F1000\nG1 X2 E0.00002\nG1 X3 E0.00002\nG1 X4 E0.00001\nM30\n");
    CHECK(convert("") == "G90\nM82\nM30\n");
}

TEST_CASE("Beckhoffcode is the default G-code flavor", "[BeckhoffCode]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    CHECK(config.opt_enum<GCodeFlavor>("gcode_flavor") == gcfBeckhoffcode);
    CHECK(config.opt_serialize("gcode_flavor") == "beckhoffcode");
}

TEST_CASE("G-code flavor combo box entries match the enum values", "[BeckhoffCode]")
{
    // The GUI uses the enum value as the index into the list of offered flavors.
    const ConfigOptionDef *def = print_config_def.get("gcode_flavor");
    REQUIRE(def != nullptr);
    REQUIRE(def->enum_keys_map != nullptr);
    for (size_t i = 0; i < def->enum_values.size(); ++i)
        CHECK(def->enum_keys_map->at(def->enum_values[i]) == int(i));
}

TEST_CASE("Beckhoffcode writes every number the same way", "[BeckhoffCode]")
{
    const std::string in = "G1 Z.6\nG1 X119.418 Y109.505 Z.6 F9000\nG1 X205.0 Y1.0 F1000.0\nG2 X-.5 Y10 I.25 J-1.50000 E1\n";
    CHECK(convert(in) == "G90\nM82\nG1 Z0.6 F1000\nG1 X119.418 Y109.505 Z0.6 F9000\nG1 X205 Y1 F1000\n"
                         "G2 X-0.5 Y10 I0.25 J-1.5 E0.00001\nM30\n");
}
