// The Line Type Path view: the colors of the Line Type view on thin centre lines.
#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <string>

#include "libvgcode/include/PathVertex.hpp"
#include "libvgcode/include/Types.hpp"
#include "libvgcode/include/Viewer.hpp"
#include "slic3r/GUI/GCodeViewer.hpp"

using libvgcode::EGCodeExtrusionRole;
using libvgcode::EMoveType;
using libvgcode::EViewType;
using libvgcode::PathVertex;

TEST_CASE("The Line Type Path view has the colors of the Line Type view", "[LibVGCodePathView]")
{
    libvgcode::Viewer viewer;
    auto color = [&viewer](EViewType view, const PathVertex& v) {
        viewer.set_view_type(view);
        return viewer.get_vertex_color(v);
    };

    PathVertex v;
    v.type = EMoveType::Extrude;
    for (std::size_t i = 0; i < libvgcode::GCODE_EXTRUSION_ROLES_COUNT; ++i) {
        v.role = EGCodeExtrusionRole(i);
        INFO("role " << i);
        CHECK(color(EViewType::FeatureTypePath, v) == color(EViewType::FeatureType, v));
        CHECK(color(EViewType::FeatureTypePath, v) == viewer.get_extrusion_role_color(v.role));
    }
    for (EMoveType type : { EMoveType::Travel, EMoveType::Wipe, EMoveType::Retract, EMoveType::Unretract, EMoveType::Seam }) {
        v.type = type;
        INFO("move " << int(type));
        CHECK(color(EViewType::FeatureTypePath, v) == color(EViewType::FeatureType, v));
    }
}

TEST_CASE("An unretraction in a move has a color of its own in both line type views while it is shown", "[LibVGCodePathView]")
{
    libvgcode::Viewer viewer;
    PathVertex        v;
    v.role = EGCodeExtrusionRole::ExternalPerimeter;
    for (const EMoveType type : { EMoveType::Extrude, EMoveType::Travel })
        for (const EViewType view : { EViewType::FeatureType, EViewType::FeatureTypePath }) {
            viewer.set_view_type(view);
            v.type       = type;
            v.unretracts = false;
            const libvgcode::Color own = viewer.get_vertex_color(v);
            v.unretracts               = true;
            CHECK(viewer.get_vertex_color(v) == viewer.get_option_color(libvgcode::EOptionType::UnretractPaths));
            CHECK(viewer.get_vertex_color(v) != own);
        }
}

TEST_CASE("The Line Type Path view is offered right after the Line Type view and keeps its name", "[LibVGCodePathView]")
{
    using Slic3r::GUI::GCodeViewer;
    CHECK(GCodeViewer::view_type_to_config_name(EViewType::FeatureTypePath) == "feature_type_path");
    EViewType type = EViewType::Summary;
    REQUIRE(GCodeViewer::view_type_from_config_name("feature_type_path", type));
    CHECK(type == EViewType::FeatureTypePath);

    const auto choices = GCodeViewer::default_view_type_choices();
    for (std::size_t i = 0; i + 1 < choices.size(); ++i)
        if (choices[i].first == "feature_type") {
            CHECK(choices[i + 1].first == "feature_type_path");
            CHECK(choices[i + 1].second == "Line Type Path");
            return;
        }
    FAIL("no feature_type");
}
