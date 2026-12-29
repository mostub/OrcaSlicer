#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include "libslic3r/BeckhoffCode.hpp"
#include "libslic3r/BeckhoffRetraction.hpp"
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

// The G-code with its retractions moved, handed over in blocks that end anywhere.
static std::string retract_moving(const std::string &gcode, const BeckhoffRetraction &retraction, size_t block = 7)
{
    BeckhoffRetractionFilter filter(retraction);
    std::string              out;
    for (size_t i = 0; i < gcode.size(); i += block)
        out += filter.process(std::string_view(gcode).substr(i, block));
    return out + filter.flush();
}

// The exported file after both steps.
static std::string convert(const std::string &gcode, const BeckhoffRetraction &retraction)
{
    return convert(retract_moving(gcode, retraction));
}

// 1.2 mm in 120 ms for both, which is F600.
static BeckhoffRetraction timed_retraction()
{
    BeckhoffRetraction retraction;
    retraction.retract_time     = 120.;
    retraction.wipe_length      = 1.2;
    retraction.unretract_time   = 120.;
    retraction.unretract_length = 1.2;
    return retraction;
}

// A 100 mm line, a 50 mm travel with a retraction and an 30 mm line.
static const std::string two_lines = "M83\n;TYPE:Outer wall\nG1 X0 Y50 F156000\nG1 X100 E5 F7200\nG1 E-.8 F2700\n"
                                     "G1 X150 F156000\nG1 E.8 F2100\nG1 Y80 E2 F7200\n";

TEST_CASE("Beckhoffcode retracts and unretracts in a move of the set time", "[BeckhoffCode]")
{
    CHECK(convert(two_lines, timed_retraction()) ==
          "G90\nM82\nG1 X0 Y50 F156000\nG1 X100 E0.00001 F7200\nG1 X101.2 E0 F600\nG1 X150 F156000\n"
          "G1 Y51.2 E0.00001 F600\nG1 Y80 E0.00002 F7200\nM30\n");
}

TEST_CASE("Beckhoffcode moves only the part whose time is set", "[BeckhoffCode]")
{
    BeckhoffRetraction retraction = timed_retraction();
    retraction.unretract_time     = 0.;
    CHECK(convert(two_lines, retraction) ==
          "G90\nM82\nG1 X0 Y50 F156000\nG1 X100 E0.00001 F7200\nG1 X101.2 E0 F600\nG1 X150 F156000\n"
          "G1 E0.00001 F2100\nG1 Y80 E0.00002 F7200\nM30\n");
    retraction                = timed_retraction();
    retraction.retract_time   = 0.;
    CHECK(convert(two_lines, retraction) ==
          "G90\nM82\nG1 X0 Y50 F156000\nG1 X100 E0.00001 F7200\nG1 E0 F2700\nG1 X150 F156000\n"
          "G1 Y51.2 E0.00001 F600\nG1 Y80 E0.00002 F7200\nM30\n");
}

TEST_CASE("Beckhoffcode stays the same while the retraction times are 0", "[BeckhoffCode]")
{
    BeckhoffRetraction retraction = timed_retraction();
    retraction.retract_time       = 0.;
    retraction.unretract_time     = 0.;
    retraction.retract_offset     = -1.;
    retraction.unretract_offset   = 1.;
    CHECK(convert(two_lines, retraction) == convert(two_lines));
    // Without a length there is no move to put the retraction in.
    retraction                  = timed_retraction();
    retraction.wipe_length      = 0.;
    retraction.unretract_length = 0.;
    CHECK(convert(two_lines, retraction) == convert(two_lines));
}

TEST_CASE("Beckhoffcode offsets the retraction and the unretraction along the path", "[BeckhoffCode]")
{
    BeckhoffRetraction retraction = timed_retraction();
    SECTION("negative, across the end of the line") {
        retraction.retract_offset   = -0.5;
        retraction.unretract_offset = -0.5;
        CHECK(convert(two_lines, retraction) ==
              "G90\nM82\nG1 X0 Y50 F156000\nG1 X99.5 E0.00001 F7200\nG1 X100 E0 F600\nG1 X100.7 E-0.00001\n"
              "G1 X149.5 F156000\nG1 X150 E0 F600\nG1 Y50.7 E0.00001\nG1 Y80 E0.00002 F7200\nM30\n");
    }
    SECTION("no further from the line than they are long, where the slicer does not change the line") {
        retraction.retract_offset   = GENERATE(-3., -1.2);
        retraction.unretract_offset = -3.;
        CHECK(convert(two_lines, retraction) ==
              "G90\nM82\nG1 X0 Y50 F156000\nG1 X98.8 E0.00001 F7200\nG1 X100 E0 F600\nG1 X148.8 F156000\n"
              "G1 X150 E0.00001 F600\nG1 Y80 E0.00002 F7200\nM30\n");
    }
}

TEST_CASE("Beckhoffcode makes a line longer or shorter where the slicer marks it", "[BeckhoffCode]")
{
    BeckhoffRetraction retraction = timed_retraction();
    const std::string  before     = "M83\n;TYPE:Outer wall\nG1 X0 Y50 F156000\nG1 X100 E5 F7200\n";
    const std::string  after      = "G1 E.8 F2100\n;WIDTH:0.4\nG1 Y80 E3 F7200\n";
    const std::string  retract    = "G1 E-.8 F2700\n";
    const std::string  first_line = "M83\n;TYPE:Outer wall\nG1 X0 Y50 F156000\n";
    SECTION("longer at its end, also around a corner") {
        retraction.retract_offset = 3.;
        CHECK(retract_moving(before + ";BECKHOFF_OFFSET:EXTEND_END\nG1 X102 F156000\n;BECKHOFF_OFFSET:EXTEND_END\nG1 Y51\n" + retract +
                                 "G1 X150 Y50\n" + after, retraction).find(
                  first_line + "G1 X100 E5 F7200\n;BECKHOFF_LINE_END:100,50\nG1 X102 E0.1\nG1 Y51 E0.05\n;BECKHOFF_RETRACT_START\n") == 0);
    }
    SECTION("shorter at its end") {
        retraction.retract_offset = -3.;
        CHECK(retract_moving(before + ";BECKHOFF_OFFSET:CUT_END:1.8\nG1 X98.2 F156000\n" + retract + "G1 X150 Y50\n" + after, retraction).find(
                  first_line + "G1 X97 E4.85 F7200\n;BECKHOFF_RETRACT_START\nG1 X98.2 E-0.8 F600\n;BECKHOFF_RETRACT_END\n"
                               ";BECKHOFF_LINE_END:100,50\nG1 X150 Y50 F2700\n") == 0);
    }
    SECTION("longer at its start") {
        retraction.unretract_offset = -3.;
        CHECK(retract_moving(before + retract + "G1 X147 Y50 F156000\nG1 X148.2\n;BECKHOFF_OFFSET:EXTEND_START\nG1 X150\n" + after, retraction)
                  .find("G1 X147 Y50 F156000\n;BECKHOFF_UNRETRACT:1\nG1 X148.2 E0.8 F600\n;BECKHOFF_UNRETRACT_END\n;WIDTH:0.4\n"
                        ";BECKHOFF_LINE_START:150,50\nG1 X150 E0.18 F7200\nG1 Y80 E3 F7200\n") != std::string::npos);
    }
    SECTION("shorter at its start") {
        retraction.unretract_offset = 3.;
        CHECK(retract_moving(before + retract + "G1 X150 Y53 F156000\n;BECKHOFF_OFFSET:CUT_START:3\nG1 X150 Y50\n" + after, retraction)
                  .find("G1 X150 Y53 F156000\n;WIDTH:0.4\n;BECKHOFF_LINE_START:150,50\n;BECKHOFF_UNRETRACT:0.869565217\nG1 Y54.2 E0.92 F600\n"
                        ";BECKHOFF_UNRETRACT_END\nG1 Y80 E2.58 F7200\n") != std::string::npos);
    }
    SECTION("not at all where nothing would be left of it") {
        const std::string out = retract_moving(before + retract + "G1 X150 Y80 F156000\n;BECKHOFF_OFFSET:CUT_START:30\nG1 X150 Y50\n" + after, retraction);
        CHECK(out.find("G1 X150 Y80 F156000\nG1 X150 Y50\n") != std::string::npos);
    }
}

TEST_CASE("Beckhoffcode moves the retraction in front of a tool change", "[BeckhoffCode]")
{
    // The unretraction behind it and what the filament change G-code does stay as they are.
    const std::string change = "G1 E-2 F2700\nT1\nG1 X50 F6000\nG1 E3 F2100\nG1 X60 E1 F1200\n";
    CHECK(retract_moving("M83\nG1 X10 E1 F1200\n;WIPE_START\nG1 X8.8 E-1 F9000\n;WIPE_END\n;BECKHOFF_OFFSET:TOOL_CHANGE\n" + change, timed_retraction()) ==
          "M83\nG1 X10 E1 F1200\n;WIPE_START\n;BECKHOFF_RETRACT_START\nG1 X8.8 E-1 F600\n;BECKHOFF_RETRACT_END\n;WIPE_END\n" + change);
}

TEST_CASE("Beckhoffcode keeps the time of a retraction on a short line and a short travel", "[BeckhoffCode]")
{
    BeckhoffRetraction retraction = timed_retraction();
    SECTION("at most half of a short line is used") {
        retraction.retract_offset = -5.;
        retraction.unretract_time = 0.;
        CHECK(convert("M83\nG1 X0 Y0 F6000\nG1 X1 E1 F1200\nG1 E-1\nG1 X21 F6000\nG1 E1\n", retraction) ==
              "G90\nM82\nG1 X0 Y0 F6000\nG1 X0.5 E0.00001 F1200\nG1 X1 E0 F600\nG1 X1.7 E-0.00001\nG1 X21 F6000\nG1 E0\nM30\n");
    }
    SECTION("both share a short travel and a short line") {
        // 0.9 mm each in 120 ms
        CHECK(convert("M83\nG1 X0 Y0 F6000\nG1 X10 E1\nG1 E-1\nG1 X11.2\nG1 E1\nG1 X11.8 E1\n", retraction) ==
              "G90\nM82\nG1 X0 Y0 F6000\nG1 X10 E0.00001\nG1 X10.9 E0 F450\nG1 X11.2 E0.00001\nG1 X11.8 E0.00002\nM30\n");
    }
    SECTION("the unretraction starts in front of a line that is too short for it") {
        CHECK(convert("M83\nG1 X0 Y0 F6000\nG1 X10 E1\nG1 E-1\nG1 X20\nG1 E1\nG1 X21 E1\n", retraction) ==
              "G90\nM82\nG1 X0 Y0 F6000\nG1 X10 E0.00001\nG1 X11.2 E0 F600\nG1 X19.8 F6000\nG1 X20 E0.00001 F600\nG1 X21 E0.00002\nM30\n");
    }
    SECTION("the retraction leaves out what the unretraction at the start of its line took") {
        // The unretraction covers 0.7 of the 1 mm line, the retraction the rest.
        retraction.unretract_length = 0.7;
        retraction.retract_offset   = -0.3;
        CHECK(convert("M83\nG1 X-9 Y0 F6000\nG1 X0 E1\nG1 E-1\nG1 X20\nG1 E1\nG1 X21 E1\nG1 E-1\nG1 X40\nG1 E1\n", retraction)
                  .find("G1 X20.7 E0 F350\nG1 X21 E-0.00001 F600\nG1 X21.9 E-0.00002\n") != std::string::npos);
    }
    SECTION("no travel at all keeps the standing retraction") {
        const std::string gcode = "M83\nG1 X0 Y0 F6000\nG1 X10 E1\nG1 E-1\nG1 E1\nG1 X20 E1\n";
        CHECK(convert(gcode, retraction) == convert(gcode));
    }
}

TEST_CASE("Beckhoffcode limits the speed of a timed retraction", "[BeckhoffCode]")
{
    BeckhoffRetraction retraction = timed_retraction();
    retraction.unretract_time     = 0.;
    SECTION("not below 1 mm/s") {
        retraction.retract_time = 10000.;
        CHECK(convert(two_lines, retraction).find("G1 X101.2 E0 F60\n") != std::string::npos);
    }
    SECTION("not above the travel speed") {
        retraction.retract_time = 1.;
        retraction.max_speed    = 100.;
        CHECK(convert(two_lines, retraction).find("G1 X101.2 E0 F6000\n") != std::string::npos);
    }
}

TEST_CASE("Beckhoffcode retracts along the wipe and never unretracts in the descent", "[BeckhoffCode]")
{
    // The nozzle wipes 1.2 mm back, hops 0.3 mm up over 0.4 mm and comes down at the next line.
    const std::string line = "M83\nG1 X0 Y0 Z1 F6000\nG1 X10 E1 F1200\nG1 E-.6 F2700\n;WIPE_START\nG1 F9600\nG1 X8.8 Y0 E-.2\n;WIPE_END\n"
                             "G1 X9.2 Y0 Z1.3 F60000\n";
    const std::string converted = "G90\nM82\nG1 X0 Y0 Z1 F6000\nG1 X10 E0.00001 F1200\nG1 X8.8 Y0 E0 F600\nG1 X9.2 Y0 Z1.3 F60000\n";
    BeckhoffRetraction retraction = timed_retraction();
    SECTION("down at the start of the line") {
        // An unretraction in front of the line would lie in the descent.
        retraction.unretract_offset = GENERATE(0., -1.);
        CHECK(convert(line + "G1 X30 Y0\nG1 Z1\nG1 E.8 F2100\nG1 X40 E1 F1200\n", retraction) ==
              converted + "G1 X30 Y0\nG1 Z1\nG1 X31.2 E0.00001 F600\nG1 X40 E0.00002 F1200\nM30\n");
    }
    SECTION("down on the track of the line") {
        retraction.unretract_offset = -1.;
        CHECK(convert(line + "G1 X30 Y1\nG1 Z1\nG1 X30 Y0\nG1 E.8 F2100\nG1 X40 E1 F1200\n", retraction) ==
              converted + "G1 X30 Y1\nG1 Z1\nG1 X30 Y0 E0.00001 F600\nG1 X30.2 E0.00002\nG1 X40 E0.00003 F1200\nM30\n");
    }
}

TEST_CASE("Beckhoffcode continues into the travel where no line is left to wipe over", "[BeckhoffCode]")
{
    // The line is 0.8 mm long, so the wipe can only go back over that much.
    BeckhoffRetraction retraction = timed_retraction();
    retraction.unretract_time     = 0.;
    CHECK(convert("M83\nG1 X9.2 Y0 F6000\nG1 X10 E1 F1200\n;WIPE_START\nG1 X9.2 Y0 E-.1\n;WIPE_END\nG1 X9.2 Y20 F6000\nG1 E1\n", retraction) ==
          "G90\nM82\nG1 X9.2 Y0 F6000\nG1 X10 E0.00001 F1200\nG1 X9.2 Y0 E0 F600\nG1 X9.2 Y0.4 E-0.00001\nG1 X9.2 Y20 F6000\nG1 E0\nM30\n");
}

TEST_CASE("Beckhoffcode divides an arc around its centre", "[BeckhoffCode]")
{
    // A quarter of a circle of 10 mm around the origin; the retraction starts halfway.
    BeckhoffRetraction retraction = timed_retraction();
    retraction.unretract_time     = 0.;
    retraction.retract_offset     = -100.;
    retraction.wipe_length        = 100.;
    retraction.retract_time       = 1000.;
    const std::string arc = GENERATE("G3 X0 Y10 I-10 J0 E1", "G3 X0 Y10 R10 E1");
    CAPTURE(arc);
    const std::string out = convert("M83\nG1 X10 Y0 F6000\n" + arc + "\nG1 E-1\nG1 X-200\nG1 E1\n", retraction);
    CHECK(out.find("G3 X7.07107 Y7.07107 I-10 J0 E0.00001\n") != std::string::npos);
    CHECK(out.find("G3 X0 Y10 I-7.07107 J-7.07107 E0 F6000\n") == std::string::npos);
    CHECK(out.find("G3 X0 Y10 I-7.07107 J-7.07107 E0") != std::string::npos);
}

TEST_CASE("Beckhoffcode leaves the retractions of custom G-code, tool changes and the prime tower alone", "[BeckhoffCode]")
{
    const std::string retraction = "G1 X10 E1 F1200\nG1 E-1 F2700\nG1 X50 F6000\nG1 E1 F2100\nG1 X60 E1 F1200\n";
    for (const std::string &gcode : {"M83\n;TYPE:Custom\n" + retraction, "M83\n;TYPE:Prime tower\n" + retraction,
                                     std::string("M83\nG1 X10 E1 F1200\nG1 E-1 F2700\nT1\nG1 X50 F6000\nG1 E1 F2100\nG1 X60 E1 F1200\n")}) {
        CAPTURE(gcode);
        CHECK(convert(gcode, timed_retraction()) == convert(gcode));
    }
    // The layer after the start G-code is the slicer's again.
    CHECK(convert("M83\n;TYPE:Custom\nG1 E5\n;LAYER_CHANGE\n" + retraction, timed_retraction()).find("G1 X11.2 E0.00001 F600\n") !=
          std::string::npos);
}

TEST_CASE("Beckhoffcode maps every input line to the lines written up to it", "[BeckhoffCode]")
{
    std::istringstream  in(two_lines);
    std::ostringstream  out;
    std::vector<size_t> line_map;
    beckhoff_code_convert(in, out, &line_map);
    // M83, comment, travel, line, standing retraction, travel, standing unretraction, line
    CHECK(line_map == std::vector<size_t>{2, 2, 3, 4, 5, 6, 7, 8});
}

TEST_CASE("The Beckhoff retraction is off by default and read from the configuration", "[BeckhoffCode]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    CHECK_FALSE(BeckhoffRetraction::from_config(config).enabled());

    config.set_deserialize_strict({{"beckhoff_retract_time", "120"}, {"beckhoff_wipe_length", "1.5"}, {"beckhoff_retract_offset", "-0.5"},
                                   {"beckhoff_unretract_time", "80"}, {"beckhoff_unretract_length", "2"}, {"beckhoff_unretract_offset", "0.3"},
                                   {"travel_speed", "250"}});
    const BeckhoffRetraction retraction = BeckhoffRetraction::from_config(config);
    CHECK(retraction.enabled());
    CHECK_THAT(retraction.retract_time, Catch::Matchers::WithinAbs(120., 1e-9));
    CHECK_THAT(retraction.wipe_length, Catch::Matchers::WithinAbs(1.5, 1e-9));
    CHECK_THAT(retraction.retract_offset, Catch::Matchers::WithinAbs(-0.5, 1e-9));
    CHECK_THAT(retraction.unretract_time, Catch::Matchers::WithinAbs(80., 1e-9));
    CHECK_THAT(retraction.unretract_length, Catch::Matchers::WithinAbs(2., 1e-9));
    CHECK_THAT(retraction.unretract_offset, Catch::Matchers::WithinAbs(0.3, 1e-9));
    CHECK_THAT(retraction.max_speed, Catch::Matchers::WithinAbs(250., 1e-9));
    // A configuration from before the options leaves the export as it was.
    CHECK_FALSE(BeckhoffRetraction::from_config(DynamicPrintConfig()).enabled());
}

TEST_CASE("Beckhoffcode puts no line without a move into a timed retraction", "[BeckhoffCode]")
{
    // The speed changes 1 mm before the end of the line and at the start of the next one.
    BeckhoffRetraction retraction = timed_retraction();
    retraction.wipe_length        = 2.4;
    retraction.retract_offset     = -2.;
    CHECK(convert("M83\nG1 X0 Y0 F6000\nG1 X9 E1 F1200\nG1 F1800\nG1 X10 E1\nG1 E-1 F2700\nG1 X50 F6000\nG1 E1 F2100\nG1 F1500\nG1 X60 E1\n",
                  retraction) ==
          "G90\nM82\nG1 X0 Y0 F6000\nG1 X8 E0.00001 F1200\nG1 X9 E0\nG1 X10 E-0.00001\nG1 X10.4 E-0.00002\nG1 X50 F6000\n"
          "G1 X51.2 E-0.00001 F600\nG1 X60 E0 F1500\nM30\n");
}

TEST_CASE("The Beckhoff retraction passes every other line on in its place and marks its moves", "[BeckhoffCode]")
{
    const std::string gcode = "; header\nM83\n;TYPE:Outer wall\n;WIDTH:0.4\nG1 X0 Y0 F6000\nG1 X10 E1 F1200 ; line\nM107\n"
                              ";WIPE_START\nG1 F9600\nG1 X8.8 Y0 E-.6\n;WIPE_END\nG1 E-.4 F6000\n;LAYER_CHANGE\n;Z:1\nM204 S500\nG1 X30 Y0 F60000\n"
                              "G1 E1 F6000\n;TYPE:Inner wall\nG1 F1500\nG1 X40 E1\n; end\nM2";
    for (size_t block : {size_t(1), size_t(7), gcode.size()}) {
        CAPTURE(block);
        CHECK(retract_moving(gcode, timed_retraction(), block) ==
              "; header\nM83\n;TYPE:Outer wall\n;WIDTH:0.4\nG1 X0 Y0 F6000\nG1 X10 E1 F1200 ; line\nM107\n"
              ";WIPE_START\n;BECKHOFF_RETRACT_START\nG1 X8.8 Y0 E-1 F600\n;BECKHOFF_RETRACT_END\n;WIPE_END\n"
              ";LAYER_CHANGE\n;Z:1\nM204 S500\nG1 X30 Y0 F60000\n"
              ";TYPE:Inner wall\n;BECKHOFF_UNRETRACT:0.892857143\nG1 X31.2 E1.12 F600\n;BECKHOFF_UNRETRACT_END\nG1 X40 E0.88 F1500\n; end\nM2");
    }
}

TEST_CASE("A line whose end retracts has less filament and the next one its own", "[BeckhoffCode]")
{
    // The retraction takes the last 1 of 10 mm, 0.2 mm of filament.
    BeckhoffRetraction retraction = timed_retraction();
    retraction.retract_offset     = -1.;
    const std::string gcode = "M83\nG1 X0 Y0 F6000\nG1 X10 E2 F1200\nG1 E-1 F6000\nG1 X30\nG1 E1\nG1 X40 E2 F1200\n";
    SECTION("moving on the line") {
        CHECK(retract_moving(gcode, retraction) ==
              "M83\nG1 X0 Y0 F6000\nG1 X9 E1.8 F1200\n;BECKHOFF_RETRACT_START\nG1 X10 E-0.83333333 F600\nG1 X10.2 E-0.16666667\n"
              ";BECKHOFF_RETRACT_END\nG1 X30 F6000\n;BECKHOFF_UNRETRACT:0.806451613\nG1 X31.2 E1.24 F600\n;BECKHOFF_UNRETRACT_END\n"
              "G1 X40 E1.76 F1200\n");
    }
    SECTION("standing") {
        retraction.unretract_time = 0.;
        CHECK(retract_moving(gcode, retraction).find("G1 X30 F6000\nG1 E1\nG1 X40 E2 F1200\n") != std::string::npos);
    }
    SECTION("moving across the start of the line") {
        // 0.6 mm in the travel and 0.6 mm on the line, which has 0.12 mm of filament there.
        retraction.unretract_offset = -0.6;
        const std::string out       = retract_moving(gcode, retraction);
        CHECK(out.find(";BECKHOFF_UNRETRACT:1\nG1 X30 E0.5 F600\n;BECKHOFF_UNRETRACT:0.806451613\nG1 X30.6 E0.62\n;BECKHOFF_UNRETRACT_END\n"
                       "G1 X40 E1.88 F1200\n") != std::string::npos);
    }
    SECTION("absolute E follows until it is set again") {
        const std::string absolute = "M82\nG1 X0 Y0 F6000\nG1 X10 E2 F1200\nG1 E1 F6000\nG1 X30\nG1 E2\nG1 X40 E4 F1200\nG92 E0\nG1 X50 E2\n";
        CHECK(retract_moving(absolute, retraction) ==
              "M82\nG1 X0 Y0 F6000\nG1 X9 E1.8 F1200\n;BECKHOFF_RETRACT_START\nG1 X10 E0.96666667 F600\nG1 X10.2 E0.8\n;BECKHOFF_RETRACT_END\n"
              "G1 X30 F6000\n;BECKHOFF_UNRETRACT:0.806451613\nG1 X31.2 E2.04 F600\n;BECKHOFF_UNRETRACT_END\n"
              "G1 X40 E3.8 F1200\nG92 E0\nG1 X50 E2\n");
    }
}

TEST_CASE("The general retraction options have no effect on Beckhoffcode and stay as they are for the others", "[BeckhoffCode]")
{
    const std::string flavor = GENERATE("beckhoffcode", "marlin2", "klipper");
    const double      time   = GENERATE(0., 120.);
    CAPTURE(flavor, time);
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({{"gcode_flavor", flavor}, {"beckhoff_retract_time", std::to_string(time)}, {"beckhoff_wipe_length", "1.5"},
                                   {"beckhoff_retract_offset", "-0.5"}, {"wipe", time > 0. ? "0" : "1"}, {"filament_wipe", time > 0. ? "0" : "1"},
                                   {"retraction_length", "0"}, {"retract_restart_extra", "0.3"}, {"retraction_speed", "17"},
                                   {"deretraction_speed", "18"}, {"wipe_distance", "2"}, {"retract_before_wipe", "70%"},
                                   {"retract_after_wipe", "20%"}, {"filament_retraction_length", "4"}, {"filament_wipe_distance", "3"},
                                   {"filament_retract_before_wipe", "10%"}, {"filament_retract_after_wipe", "5%"},
                                   {"filament_retract_restart_extra", "0.5"}, {"filament_retraction_speed", "21"},
                                   {"filament_deretraction_speed", "22"}, {"z_hop", "0.7"}, {"filament_z_hop", "0.3"}});
    const DynamicPrintConfig before = config;
    BeckhoffRetraction::replace_retraction_options(config);
    if (flavor != "beckhoffcode") {
        CHECK(config.diff(before).empty());
        return;
    }
    const auto check = [&config](const char *key, double value) {
        CAPTURE(key);
        const auto *option = dynamic_cast<const ConfigOptionVector<double> *>(config.option(key));
        REQUIRE(option != nullptr);
        REQUIRE_FALSE(option->values.empty());
        CHECK_THAT(option->values.front(), Catch::Matchers::WithinAbs(value, 1e-9));
        const std::string filament_key = std::string("filament_") + key;
        const auto       *filament     = dynamic_cast<const ConfigOptionVectorBase *>(config.option(filament_key));
        REQUIRE(filament != nullptr);
        CHECK(filament->is_nil(0));
    };
    check("retraction_length", BeckhoffRetraction::amount);
    check("retract_restart_extra", 0.);
    check("retraction_speed", BeckhoffRetraction::standing_speed);
    check("deretraction_speed", BeckhoffRetraction::standing_speed);
    // The nozzle follows the line up to the end of the retraction, whatever the wipe option says.
    check("wipe_distance", time > 0. ? 1. : 0.);
    CHECK(config.option<ConfigOptionBools>("wipe")->get_at(0) == (time > 0.));
    CHECK(config.option<ConfigOptionBoolsNullable>("filament_wipe")->is_nil(0));
    check("retract_before_wipe", 0.);
    check("retract_after_wipe", 0.);
    // The Z hop is no part of the retraction.
    CHECK(config.opt_float("z_hop", 0) == before.opt_float("z_hop", 0));
    CHECK(*config.option("filament_z_hop") == *before.option("filament_z_hop"));
}
