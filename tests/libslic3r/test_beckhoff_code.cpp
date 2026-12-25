#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <sstream>
#include <string>
#include <vector>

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

static std::string convert(const std::string &gcode, const BeckhoffRetraction &retraction, std::vector<size_t> *line_map = nullptr)
{
    std::istringstream in(gcode);
    std::ostringstream out;
    beckhoff_code_convert(in, out, line_map, retraction);
    return out.str();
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
          "G90\nM82\nG1 X0 Y50 F156000\nG1 X100 E0.00001 F7200\nG1 X101.2 E0 F600\nG1 X148.8 F156000\n"
          "G1 X150 E0.00001 F600\nG1 Y80 E0.00002 F7200\nM30\n");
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
          "G90\nM82\nG1 X0 Y50 F156000\nG1 X100 E0.00001 F7200\nG1 E0 F2700\nG1 X148.8 F156000\n"
          "G1 X150 E0.00001 F600\nG1 Y80 E0.00002 F7200\nM30\n");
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

TEST_CASE("Beckhoffcode offsets the retraction onto the line or into the travel", "[BeckhoffCode]")
{
    BeckhoffRetraction retraction = timed_retraction();
    SECTION("negative, across the end of the line") {
        retraction.retract_offset   = -0.5;
        retraction.unretract_offset = -0.5;
        CHECK(convert(two_lines, retraction) ==
              "G90\nM82\nG1 X0 Y50 F156000\nG1 X99.5 E0.00001 F7200\nG1 X100 E0 F600\nG1 X100.7 E-0.00001\n"
              "G1 X148.3 F156000\nG1 X149.5 E0 F600\nG1 X150 F156000\nG1 Y80 E0.00001 F7200\nM30\n");
    }
    SECTION("negative, complete before the end of the line") {
        retraction.retract_offset = -3.;
        CHECK(convert(two_lines, retraction) ==
              "G90\nM82\nG1 X0 Y50 F156000\nG1 X97 E0.00001 F7200\nG1 X98.2 E0 F600\nG1 X100 F7200\n"
              "G1 X148.8 F156000\nG1 X150 E0.00001 F600\nG1 Y80 E0.00002 F7200\nM30\n");
    }
    SECTION("positive") {
        retraction.retract_offset   = 2.;
        retraction.unretract_offset = 0.4;
        CHECK(convert(two_lines, retraction) ==
              "G90\nM82\nG1 X0 Y50 F156000\nG1 X100 E0.00001 F7200\nG1 X102 F156000\nG1 X103.2 E0 F600\n"
              "G1 X149.2 F156000\nG1 X150 E0.00001 F600\nG1 Y50.4 E0.00002\nG1 Y80 E0.00003 F7200\nM30\n");
    }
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
    SECTION("both windows share a short travel") {
        // 0.6 mm each in 120 ms
        CHECK(convert("M83\nG1 X0 Y0 F6000\nG1 X10 E1\nG1 E-1\nG1 X11.2\nG1 E1\nG1 X20 E1\n", retraction) ==
              "G90\nM82\nG1 X0 Y0 F6000\nG1 X10 E0.00001\nG1 X10.6 E0 F300\nG1 X11.2 E0.00001\nG1 X20 E0.00002 F6000\nM30\n");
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

TEST_CASE("Beckhoffcode retracts along the wipe and unretracts in the descent", "[BeckhoffCode]")
{
    // The nozzle wipes 1 mm back, hops 0.3 mm up over 0.4 mm and comes down at the next line.
    const std::string gcode = "M83\nG1 X0 Y0 Z1 F6000\nG1 X10 E1 F1200\nG1 E-.6 F2700\n;WIPE_START\nG1 F9600\nG1 X9 Y0 E-.2\n;WIPE_END\n"
                              "G1 X9.4 Y0 Z1.3 F60000\nG1 X30 Y0\nG1 Z1\nG1 E.8 F2100\nG1 X40 E1 F1200\n";
    CHECK(convert(gcode, timed_retraction()) ==
          "G90\nM82\nG1 X0 Y0 Z1 F6000\nG1 X10 E0.00001 F1200\nG1 X8.8 Y0 E0 F600\n"
          "G1 X9.2 Y0 Z1.3 F60000\nG1 X29.1 Y0\nG1 X30 Y0 E0.00001 F600\nG1 Z1 E0.00002\nG1 X40 E0.00003 F1200\nM30\n");
}

TEST_CASE("Beckhoffcode wipes over the wipe length whatever the wipe distance is", "[BeckhoffCode]")
{
    // Wipe distances below, at and above the wipe length of 1.2 mm.
    BeckhoffRetraction retraction = timed_retraction();
    retraction.retract_offset     = GENERATE(0., -0.5, 0.5);
    CAPTURE(retraction.retract_offset);
    const auto gcode = [](const std::string &line, const std::string &wipe, const std::string &travel) {
        return "M83\n" + line + "G1 E-.6 F2700\n;WIPE_START\nG1 F9600\n" + wipe + ";WIPE_END\n" + travel + "G1 E.8 F2100\nG1 X40 E1 F1200\n";
    };
    const auto check_same = [&](const std::string &below, const std::string &at, const std::string &above) {
        const std::string expected = convert(at, retraction);
        CHECK(convert(below, retraction) == expected);
        CHECK(convert(above, retraction) == expected);
        // The time 0 keeps the wipe distance.
        CHECK(convert(below) != convert(at));
    };
    SECTION("back over an open line and around its corner, with a sloped Z-hop") {
        const std::string line = "G1 X10 Y0 Z1 F6000\nG1 Y9 E1 F1200\nG1 X11 E.1\n";
        check_same(gcode(line, "G1 X10.5 Y9 E-.2\n", "G1 X10.9 Y9 Z1.3 F60000\nG1 X30 Y9\nG1 Z1\n"),
                   gcode(line, "G1 X10 Y9 E-.1\nG1 X10 Y8.8 E-.1\n", "G1 X10.39998 Y8.804 Z1.3 F60000\nG1 X30 Y9\nG1 Z1\n"),
                   gcode(line, "G1 X10 Y9 E-.1\nG1 X10 Y6 E-.1\n", "G1 X10.395575 Y6.059336 Z1.3 F60000\nG1 X30 Y9\nG1 Z1\n"));
    }
    SECTION("on over the start of a loop, with a normal Z-hop") {
        const std::string line   = "G1 X0 Y0 Z1 F6000\nG1 X1 E1 F1200\nG1 Y10 E1\nG1 X0 E1\nG1 Y0.1 E1\n";
        const std::string travel = "G1 Z1.4 F60000\nG1 X30 Y9\nG1 Z1\n";
        // The wipe starts at the end of the loop, which the seam gap keeps open.
        check_same(gcode(line, "G1 X0.5 Y0.05 E-.2\n", travel), gcode(line, "G1 X1 Y0 E-.1\nG1 X1 Y0.195012 E-.1\n", travel),
                   gcode(line, "G1 X1 Y0 E-.1\nG1 X1 Y2 E-.1\n", travel));
    }
    SECTION("with a Z-hop along an arc") {
        const std::string line = "G1 X0 Y0 Z1 F6000\nG1 X10 E1 F1200\n";
        const std::string hop  = "G3 Z1.4 I0.5 J0 F60000\nG1 X30 Y9\nG1 Z1\n";
        check_same(gcode(line, "G1 X9.5 Y0 E-.2\n", hop), gcode(line, "G1 X8.8 Y0 E-.2\n", hop), gcode(line, "G1 X7 Y0 E-.2\n", hop));
    }
}

TEST_CASE("Beckhoffcode continues into the travel where no line is left to wipe over", "[BeckhoffCode]")
{
    // The line is 0.8 mm long, the wipe goes back over all of it.
    BeckhoffRetraction retraction = timed_retraction();
    retraction.unretract_time     = 0.;
    const std::string wipe        = GENERATE("G1 X9.5 Y0 E-.1\n", "G1 X9.2 Y0 E-.1\n");
    CHECK(convert("M83\nG1 X9.2 Y0 F6000\nG1 X10 E1 F1200\n;WIPE_START\n" + wipe + ";WIPE_END\nG1 X9.2 Y20 F6000\nG1 E1\n", retraction) ==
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

TEST_CASE("Beckhoffcode maps every input line to the lines written up to it with a timed retraction", "[BeckhoffCode]")
{
    std::vector<size_t> line_map;
    convert(two_lines, timed_retraction(), &line_map);
    // M83, comment, travel, line, standing retraction, travel in three parts, standing unretraction, line
    CHECK(line_map == std::vector<size_t>{2, 2, 3, 4, 4, 7, 7, 8});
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
    retraction.unretract_offset   = 0.6;
    CHECK(convert("M83\nG1 X0 Y0 F6000\nG1 X9 E1 F1200\nG1 F1800\nG1 X10 E1\nG1 E-1 F2700\nG1 X50 F6000\nG1 E1 F2100\nG1 F1500\nG1 X60 E1\n",
                  retraction) ==
          "G90\nM82\nG1 X0 Y0 F6000\nG1 X8 E0.00001 F1200\nG1 X9 E0\nG1 X10 E-0.00001\nG1 X10.4 E-0.00002\nG1 X49.4 F6000\n"
          "G1 X50 E-0.00001 F600\nG1 X50.6 E0\nG1 X60 E0.00001 F1500\nM30\n");
}
