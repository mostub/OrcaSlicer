#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "test_utils.hpp"

#include "libslic3r/Config.hpp"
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

#include <string>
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
