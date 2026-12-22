#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "test_utils.hpp"

#include "libslic3r/Config.hpp"
#include "libslic3r/Geometry.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/Format/ProjectStrategy.hpp"
#include "libslic3r/Format/bbs_3mf.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Preset.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/Semver.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/TriangleSelector.hpp"
#include "libslic3r/miniz_extension.hpp"

#include <boost/algorithm/string/predicate.hpp>
#include <miniz.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

using namespace Slic3r;

namespace {
constexpr EnforcerBlockerType Green = EnforcerBlockerType::WALL_ZONE_GREEN;
constexpr EnforcerBlockerType Blue  = EnforcerBlockerType::WALL_ZONE_BLUE;
constexpr EnforcerBlockerType Red   = EnforcerBlockerType::WALL_ZONE_RED;

// A cube whose first six facets are painted: one green, two blue, three red.
struct Scene {
    // Keep the backup directory alive longer than its model.
    ScopedTemporaryDir backup{"orca_wall_zones"};
    Model              model;
    ModelVolume       *part;

    Scene()
    {
        model.set_backup_path(backup.string());
        ModelObject *object = model.add_object();
        part                = object->add_volume(make_cube(20, 20, 20));
        object->add_instance();
    }
    void paint_zones()
    {
        TriangleSelector selector(part->mesh());
        int              facet = 0;
        for (const EnforcerBlockerType color : {Green, Blue, Blue, Red, Red, Red})
            selector.set_facet(facet++, color);
        REQUIRE(part->wall_zone_facets.set(selector));
    }
    void paint_fuzzy_skin()
    {
        TriangleSelector selector(part->mesh());
        selector.set_facet(0, EnforcerBlockerType::FUZZY_SKIN);
        REQUIRE(part->fuzzy_skin_facets.set(selector));
    }
};

size_t count(const ModelVolume &part, EnforcerBlockerType color)
{
    return part.wall_zone_facets.get_facets_strict(part, color).indices.size();
}

void save(const std::string &path, Model &model)
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    StoreParams        params;
    params.path     = path.c_str();
    params.model    = &model;
    params.config   = &config;
    params.strategy = SaveStrategy::Zip64 | SaveStrategy::Silence;
    REQUIRE(store_bbs_3mf(params));
}

void load(const std::string &path, Model &model)
{
    struct ImportedResources {
        PlateDataPtrs        plates;
        std::vector<Preset*> presets;
        ~ImportedResources() { release_PlateData_list(plates); for (Preset *preset : presets) delete preset; }
    } resources;
    DynamicPrintConfig        config;
    ConfigSubstitutionContext substitutions{ForwardCompatibilitySubstitutionRule::Enable};
    bool                      bbs = false, orca = false;
    Semver                    version;
    REQUIRE(load_bbs_3mf(path.c_str(), &config, &substitutions, &model, &resources.plates, &resources.presets, &bbs, &orca, &version, nullptr,
                         LoadStrategy::LoadModel | LoadStrategy::LoadConfig));
}

// All the text of the archive's model files.
std::string model_xml(const std::string &path)
{
    struct Reader {
        mz_zip_archive zip{};
        ~Reader() { if (zip.m_pState) close_zip_reader(&zip); }
    } reader;
    REQUIRE(open_zip_reader(&reader.zip, path));
    std::string xml;
    for (mz_uint i = 0; i < mz_zip_reader_get_num_files(&reader.zip); ++i) {
        mz_zip_archive_file_stat stat;
        REQUIRE(mz_zip_reader_file_stat(&reader.zip, i, &stat));
        if (!boost::algorithm::ends_with(stat.m_filename, ".model"))
            continue;
        std::string data(size_t(stat.m_uncomp_size), '\0');
        REQUIRE(mz_zip_reader_extract_to_mem(&reader.zip, i, data.data(), data.size(), 0));
        xml += data;
    }
    return xml;
}
} // namespace

TEST_CASE("Painted wall zones survive a 3MF round trip", "[WallZones]")
{
    Scene source;
    source.paint_zones();
    ScopedTemporaryFile file(".3mf");
    save(file.string(), source.model);
    CHECK(model_xml(file.string()).find("paint_wall_zones=") != std::string::npos);

    Model destination;
    load(file.string(), destination);
    REQUIRE(destination.objects.size() == 1);
    const ModelVolume &part = *destination.objects.front()->volumes.front();
    CHECK(count(part, Green) == 1);
    CHECK(count(part, Blue) == 2);
    CHECK(count(part, Red) == 3);
    CHECK(part.wall_zone_facets.get_data() == source.part->wall_zone_facets.get_data());
    CHECK_FALSE(part.is_fuzzy_skin_painted());
}

TEST_CASE("Painted fuzzy skin of older projects is kept apart from the wall zones", "[WallZones]")
{
    Scene source;
    source.paint_fuzzy_skin();
    ScopedTemporaryFile file(".3mf");
    save(file.string(), source.model);
    CHECK(model_xml(file.string()).find("paint_wall_zones") == std::string::npos);

    Model destination;
    load(file.string(), destination);
    REQUIRE(destination.objects.size() == 1);
    const ModelObject &object = *destination.objects.front();
    CHECK_FALSE(object.is_wall_zone_painted());
    CHECK(object.is_fuzzy_skin_painted());
    CHECK(object.volumes.front()->fuzzy_skin_facets.get_data() == source.part->fuzzy_skin_facets.get_data());
}

TEST_CASE("Painted wall zones follow copies and new meshes of a part", "[WallZones]")
{
    Scene scene;
    scene.paint_zones();
    CHECK(scene.part->is_any_painted());
    CHECK(scene.model.objects.front()->is_wall_zone_painted());

    const Model copy(scene.model);
    CHECK(copy.objects.front()->volumes.front()->wall_zone_facets.get_data() == scene.part->wall_zone_facets.get_data());

    const auto saved = scene.part->save_painting();
    scene.part->reset_extra_facets();
    // A new mesh, as a repair or a split sets it. It comes without the shift the first mesh was centered by.
    scene.part->set_mesh(TriangleMesh(indexed_triangle_set(scene.part->mesh().its)));
    CHECK_FALSE(scene.part->is_wall_zone_painted());
    scene.part->restore_painting(saved);
    CHECK(count(*scene.part, Green) == 1);
    CHECK(count(*scene.part, Blue) == 2);
    CHECK(count(*scene.part, Red) == 3);
}

namespace {
// A 20 mm cube with its top and bottom locked, as it stands on the bed.
struct LockedCube
{
    TriangleMesh     mesh { make_cube(20., 20., 20.) };
    TriangleSelector selector { mesh };

    LockedCube() { lock(); }
    void lock() { selector.set_locked_facets(TriangleSelector::flat_facets(mesh.its, Transform3d::Identity(), TriangleSelector::WallZoneMinTiltDeg)); }

    // The first facet that faces the direction.
    int facet(const Vec3f &direction) const
    {
        const std::vector<Vec3f> normals = its_face_normals(mesh.its);
        for (size_t i = 0; i < normals.size(); ++i)
            if (normals[i].dot(direction) > 0.99f)
                return int(i);
        return -1;
    }

    // Area painted with the state, in mm2, on the locked faces and on the walls.
    std::pair<double, double> painted(EnforcerBlockerType state) const
    {
        const indexed_triangle_set its = selector.get_facets_strict(state);
        double flat = 0., walls = 0.;
        for (const stl_triangle_vertex_indices &t : its.indices) {
            const Vec3f normal = (its.vertices[t[1]] - its.vertices[t[0]]).cross(its.vertices[t[2]] - its.vertices[t[0]]);
            (std::abs(normal.normalized().z()) > 0.99f ? flat : walls) += 0.5 * normal.norm();
        }
        return { flat, walls };
    }

    void fill_smart(int facet, EnforcerBlockerType state)
    {
        selector.seed_fill_select_triangles(centroid(facet), facet, Transform3d::Identity(), {}, 90.f, 0.f, Vec3f::UnitZ(), true);
        selector.seed_fill_apply_on_triangles(state);
        selector.seed_fill_unselect_all_triangles();
    }
    void fill_connected(int facet, EnforcerBlockerType state, bool propagate = true)
    {
        selector.bucket_fill_select_triangles(centroid(facet), facet, {}, -1.f, propagate, true);
        selector.seed_fill_apply_on_triangles(state);
        selector.seed_fill_unselect_all_triangles();
    }
    void fill_planar(int facet, EnforcerBlockerType state)
    {
        selector.coplanar_paint_triangles(facet, Transform3d::Identity(), {}, 0.f, false, 0.f, Vec3f::UnitZ(), state);
        selector.seed_fill_unselect_all_triangles();
    }
    // A circle of 5 mm around a point, seen obliquely from above and from the front right.
    void brush(int facet, const Vec3f &point, EnforcerBlockerType state)
    {
        const Vec3f camera(110.f, -90.f, 120.f);
        selector.select_patch(facet, TriangleSelector::SinglePointCursor::cursor_factory(point, camera, 5.f, TriangleSelector::CIRCLE, Transform3d::Identity(), {}),
                              state, Transform3d::Identity(), true);
    }

    Vec3f centroid(int facet) const
    {
        const stl_triangle_vertex_indices &t = mesh.its.indices[facet];
        return (mesh.its.vertices[t[0]] + mesh.its.vertices[t[1]] + mesh.its.vertices[t[2]]) / 3.f;
    }
};
} // namespace

TEST_CASE("Faces tilted less than 10 degrees to the bed are flat", "[WallZones]")
{
    const TriangleMesh cube  = make_cube(20., 20., 20.);
    const auto [angle, flat] = GENERATE(table<double, int>({ {0., 4}, {9.9, 4}, {10., 0}, {10.1, 0}, {45., 0}, {79.9, 0}, {80.1, 4}, {90., 4}, {170., 0}, {171., 4} }));
    CAPTURE(angle);
    // A stretched part is measured as it stands on the bed.
    const Transform3d rotation(Eigen::AngleAxisd(Geometry::deg2rad(angle), Vec3d::UnitX()));
    const Transform3d trafo = GENERATE(false, true) ? Transform3d(rotation * Eigen::Scaling(1., 1., 3.)) : rotation;
    const std::vector<bool> facets = TriangleSelector::flat_facets(cube.its, trafo, TriangleSelector::WallZoneMinTiltDeg);
    REQUIRE(facets.size() == 12);
    CHECK(std::count(facets.begin(), facets.end(), true) == flat);
}

TEST_CASE("No tool paints a flat face", "[WallZones]")
{
    LockedCube cube;
    const int  top = cube.facet(Vec3f::UnitZ()), side = cube.facet(Vec3f::UnitX());
    REQUIRE(top >= 0);
    REQUIRE(side >= 0);
    const double wall = 400.; // mm2

    SECTION("Smart fill runs around the walls and stops at the flat faces") {
        cube.fill_smart(top, Blue);
        CHECK(cube.selector.num_facets(Blue) == 0);
        cube.fill_smart(side, Blue);
        CHECK(cube.painted(Blue).first == 0.);
        CHECK_THAT(cube.painted(Blue).second, Catch::Matchers::WithinRel(4. * wall, 1e-4));
    }
    SECTION("Planar fill") {
        cube.fill_planar(top, Red);
        CHECK(cube.selector.num_facets(Red) == 0);
        cube.fill_planar(side, Red);
        CHECK_THAT(cube.painted(Red).second, Catch::Matchers::WithinRel(wall, 1e-4));
    }
    SECTION("Triangle") {
        cube.fill_connected(top, Green, false);
        CHECK(cube.selector.num_facets(Green) == 0);
        cube.fill_connected(side, Green, false);
        CHECK_THAT(cube.painted(Green).second, Catch::Matchers::WithinRel(wall / 2., 1e-4));
    }
    SECTION("Circle on the edge of the top reaches the wall below it") {
        cube.brush(top, Vec3f(19.f, 10.f, 20.f), Green);
        CHECK(cube.painted(Green).first == 0.);
        CHECK(cube.painted(Green).second > 5.);
        // Without the lock the same stroke paints the top too.
        cube.selector.set_locked_facets({});
        cube.brush(top, Vec3f(19.f, 10.f, 20.f), Green);
        CHECK(cube.painted(Green).first > 5.);
    }
}

TEST_CASE("The eraser clears with each tool", "[WallZones]")
{
    LockedCube cube;
    const int  side = cube.facet(Vec3f::UnitX()), front = cube.facet(-Vec3f::UnitY());
    cube.fill_planar(side, Blue);
    cube.fill_planar(front, Red);

    SECTION("Fill clears the connected area of one color") {
        cube.fill_connected(side, EnforcerBlockerType::NONE);
        CHECK(cube.selector.num_facets(Blue) == 0);
        CHECK(cube.selector.num_facets(Red) == 2);
    }
    SECTION("Fill clears around a corner") {
        cube.fill_planar(front, Blue);
        cube.fill_connected(side, EnforcerBlockerType::NONE);
        CHECK(cube.selector.num_facets(Blue) == 0);
    }
    SECTION("Triangle") {
        cube.fill_connected(side, EnforcerBlockerType::NONE, false);
        CHECK(cube.selector.num_facets(Blue) == 1);
    }
    SECTION("Circle") {
        const double before = cube.painted(Blue).second;
        cube.brush(side, Vec3f(20.f, 10.f, 10.f), EnforcerBlockerType::NONE);
        const double after = cube.painted(Blue).second;
        CHECK(after < before - 50.);
        CHECK(after > 0.);
    }
    SECTION("Paint on a face that became flat stays") {
        cube.selector.set_locked_facets({});
        cube.fill_planar(cube.facet(Vec3f::UnitZ()), Blue);
        cube.lock();
        cube.fill_connected(side, EnforcerBlockerType::NONE);
        CHECK(cube.painted(Blue).second == 0.);
        CHECK_THAT(cube.painted(Blue).first, Catch::Matchers::WithinRel(400., 1e-4));
    }
}
