#include "GLGizmoFuzzySkin.hpp"

#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"

#include "slic3r/GUI/GLCanvas3D.hpp"
#include "slic3r/GUI/GUI.hpp"
#include "slic3r/GUI/GUI_App.hpp"
#include "slic3r/GUI/Shortcuts.hpp"
#include "slic3r/GUI/GUI_ObjectList.hpp"
#include "slic3r/GUI/ImGuiWrapper.hpp"
#include "slic3r/GUI/Plater.hpp"
#include "slic3r/Utils/UndoRedo.hpp"
#include "GLGizmoUtils.hpp"

#include <array>
#include <cassert>
#include <glad/gl.h>
#include <algorithm>
#include <string>
#include <utility>
#include "slic3r/GUI/Gizmos/GLGizmoPainterBase.hpp"
#include <vector>
#include "slic3r/GUI/Gizmos/GLGizmosManager.hpp"
#include <imgui.h>
#include "slic3r/GUI/Gizmos/GLGizmoBase.hpp"
#include "slic3r/GUI/Event.hpp"
#include <wx/busycursor.h>
#include "libslic3r/Color.hpp"
#include "slic3r/GUI/3DScene.hpp"
#include <memory>
#include "libslic3r/CutUtils.hpp"
#include "libslic3r/TriangleSelector.hpp"
#include "slic3r/GUI/Gizmos/GLGizmosCommon.hpp"
#include "slic3r/GUI/I18N.hpp"
#include "slic3r/GUI/GUI_Utils.hpp"

namespace Slic3r::GUI {

namespace {
const ColorRGBA ZONE_GREEN = { 0.30f, 0.75f, 0.35f, 1.f };
const ColorRGBA ZONE_BLUE  = { 0.25f, 0.50f, 0.95f, 1.f };
const ColorRGBA ZONE_RED   = { 0.90f, 0.30f, 0.30f, 1.f };
} // namespace

void GLGizmoFuzzySkin::on_shutdown()
{
    m_parent.use_slope(false);
    m_parent.toggle_model_objects_visibility(true);
    // The other painting tools share the clipper and show the cut faces.
    if (auto *clipper = m_c->object_clipper(); clipper != nullptr)
        clipper->set_open_cut(false);
}

bool GLGizmoFuzzySkin::is_cut_open() const
{
    return m_c->object_clipper()->get_position() != 0.;
}

std::string GLGizmoFuzzySkin::on_get_name() const
{
    return _u8L("Paint wall zones");
}

bool GLGizmoFuzzySkin::on_init()
{
    m_shortcut = Shortcut::GizmoFuzzySkin;

    const wxString ctrl  = GUI::shortkey_ctrl_prefix();
    const wxString shift = GUI::shortkey_shift_prefix();
    const wxString alt   = GUI::shortkey_alt_prefix();

    m_desc["remove_all"]        = _L("Erase all");
    m_desc["circle"]            = _L("Circle");
    m_desc["pointer"]           = _L("Triangles");
    m_desc["tool_type"]         = _L("Tool type");
    m_desc["tool_brush"]        = _L("Brush");
    m_desc["tool_smart_fill"]   = _L("Smart fill");
    m_desc["color"]             = _L("Color");
    m_desc["flat_faces"]        = _L("Faces tilted less than 10° to the bed are not painted.");
    m_desc["cursor_size"]       = _L("Brush size");
    m_desc["section_plane"]     = _L("Section plane");
    m_desc["paint_zone"]        = _L("Paint zone");
    m_desc["erase_zone"]        = _L("Erase zone");
    m_desc["smart_fill_angle"]  = _L("Smart fill angle");
    m_desc["planar_fill_offset"] = _L("Plane offset");

    std::pair<wxString, wxString> paint_zone_shortcut    = {_L("Left mouse button"),         m_desc["paint_zone"]};
    std::pair<wxString, wxString> erase_zone_shortcut = {shift + _L("Left mouse button"), m_desc["erase_zone"]};

    m_shortcuts_brush = {
        paint_zone_shortcut,
        erase_zone_shortcut,
        {ctrl + _L("Mouse wheel"), m_desc["cursor_size"]}
    };

    m_shortcuts_triangle = {
        paint_zone_shortcut, 
        erase_zone_shortcut
    };

    m_shortcuts_smart_fill = {
        paint_zone_shortcut,
        erase_zone_shortcut,
        {ctrl + _L("Mouse wheel"), m_desc["smart_fill_angle"]}
    };

    m_shortcuts_planar_fill = {
        paint_zone_shortcut,
        erase_zone_shortcut,
        {ctrl + _L("Mouse wheel"), m_desc["planar_fill_offset"]}
    };

    for (auto *shortcuts : {&m_shortcuts_brush, &m_shortcuts_triangle, &m_shortcuts_smart_fill, &m_shortcuts_planar_fill})
        shortcuts->emplace_back(alt + _L("Mouse wheel"), _L("Move section plane"));

    return true;
}

GLGizmoFuzzySkin::GLGizmoFuzzySkin(GLCanvas3D& parent, const std::string& icon_filename, unsigned int sprite_id)
    : GLGizmoPainterBase(parent, icon_filename, sprite_id), m_current_tool(ImGui::CircleButtonIcon)
{
}

bool GLGizmoFuzzySkin::on_tool_shortcut(Shortcut shortcut)
{
    switch (shortcut) {
    case Shortcut::PaintToolCircle:   select_tool(ImGui::CircleButtonIcon); break;
    case Shortcut::PaintToolTriangle: select_tool(ImGui::TriangleButtonIcon); break;
    case Shortcut::PaintToolFill:     select_tool(ImGui::FillButtonIcon); break;
    case Shortcut::PaintZoneGreen:    select_zone(EnforcerBlockerType::WALL_ZONE_GREEN); break;
    case Shortcut::PaintZoneBlue:     select_zone(EnforcerBlockerType::WALL_ZONE_BLUE); break;
    case Shortcut::PaintZoneRed:      select_zone(EnforcerBlockerType::WALL_ZONE_RED); break;
    case Shortcut::PaintZoneErase:    select_zone(EnforcerBlockerType::NONE); break;
    default: return false;
    }
    return true;
}

void GLGizmoFuzzySkin::clear_fill_preview()
{
    for (auto &triangle_selector : m_triangle_selectors) {
        triangle_selector->seed_fill_unselect_all_triangles();
        triangle_selector->request_update_render_data();
    }
}

void GLGizmoFuzzySkin::select_tool(wchar_t tool)
{
    if (m_current_tool == tool)
        return;
    m_current_tool = tool;
    clear_fill_preview();
}

void GLGizmoFuzzySkin::select_zone(EnforcerBlockerType zone)
{
    if (m_active_zone == zone)
        return;
    m_active_zone = zone;
    // The eraser fills in another mode than the colors.
    clear_fill_preview();
}

bool GLGizmoFuzzySkin::render_zone_button(EnforcerBlockerType zone, const std::string &label, const std::string &name, const ColorRGBA &color, float scale)
{
    const bool   active    = m_active_zone == zone;
    const ImVec2 pos       = ImGui::GetCursorScreenPos();
    const float  side      = 27.f * scale;
    const ImVec2 size      = ImVec2(std::max(side, ImGui::CalcTextSize(label.c_str()).x + 14.f * scale), side);
    const ImVec4 fill      = ImGuiWrapper::to_ImVec4(color);
    const bool   dark_tone = 0.299f * color.r() + 0.587f * color.g() + 0.114f * color.b() < 0.6f;

    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.f);
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 4.f * scale);
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(0.f, 0.f));
    ImGui::PushStyleColor(ImGuiCol_Text, dark_tone ? ImVec4(1.f, 1.f, 1.f, 1.f) : ImVec4(0.f, 0.f, 0.f, 1.f));
    ImGui::PushStyleColor(ImGuiCol_Button, fill);
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, fill);
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, fill);
    const bool clicked = ImGui::Button((label + "###zone_" + name).c_str(), size);
    ImGui::PopStyleColor(4);
    ImGui::PopStyleVar(3);
    m_imgui->record_named_item(name, "button", active);

    // The frame of the active button stands apart from its color by a ring of the panel's background.
    ImDrawList *draw_list = ImGui::GetWindowDrawList();
    const auto  frame     = [&](float inset, float thickness, const ImVec4 &frame_color) {
        draw_list->AddRect({pos.x + inset * scale, pos.y + inset * scale}, {pos.x + size.x - inset * scale, pos.y + size.y - inset * scale},
                           ImGui::ColorConvertFloat4ToU32(frame_color), 4.f * scale, 0, thickness * scale);
    };
    if (active) {
        frame(2.5f, 2.f, ImGui::GetStyleColorVec4(ImGuiCol_WindowBg));
        frame(1.f, 2.f, ImGuiWrapper::COL_ORCA);
    } else
        frame(.5f, 1.f, m_is_dark_mode ? ImVec4(.35f, .35f, .35f, 1.f) : ImVec4(.7f, .7f, .7f, 1.f));
    return clicked;
}

void GLGizmoFuzzySkin::update_locked_facets()
{
    const ModelObject *mo           = m_c->selection_info() ? m_c->selection_info()->model_object() : nullptr;
    const int          instance_idx = m_parent.get_selection().get_instance_idx();
    if (mo == nullptr || instance_idx < 0 || instance_idx >= int(mo->instances.size()))
        return;

    m_locked_trafos.resize(m_triangle_selectors.size(), Transform3d(Eigen::Scaling(0.)));
    size_t idx = 0;
    for (const ModelVolume *mv : mo->volumes) {
        if (!mv->is_model_part())
            continue;
        if (idx >= m_triangle_selectors.size())
            break;
        const Transform3d trafo = mo->instances[instance_idx]->get_transformation().get_matrix_no_offset() * mv->get_matrix_no_offset();
        if (!m_locked_trafos[idx].isApprox(trafo)) {
            m_locked_trafos[idx] = trafo;
            m_triangle_selectors[idx]->set_locked_facets(
                TriangleSelector::flat_facets(mv->mesh().its, trafo, TriangleSelector::WallZoneMinTiltDeg, get_tilt_up_direction()));
            m_triangle_selectors[idx]->request_update_render_data(true);
        }
        ++idx;
    }
}

void GLGizmoFuzzySkin::render_painter_gizmo()
{
    update_locked_facets();

    const Selection &selection = m_parent.get_selection();

    glsafe(::glEnable(GL_BLEND));
    glsafe(::glEnable(GL_DEPTH_TEST));

    render_triangles(selection);
    m_c->object_clipper()->set_open_cut(true);
    m_c->object_clipper()->render_cut();
    m_c->instances_hider()->render_cut();
    render_cursor();

    glsafe(::glDisable(GL_BLEND));
}

void GLGizmoFuzzySkin::render_tooltip_button(float x, float y)
{
    auto get_shortcuts = [this]() -> std::vector<std::pair<wxString, wxString>> {
        switch (m_tool_type) {
        case ToolType::BRUSH: return m_cursor_type == TriangleSelector::POINTER ? m_shortcuts_triangle : m_shortcuts_brush;

        case ToolType::BUCKET_FILL: return m_shortcuts_triangle;

        case ToolType::SMART_FILL: return m_fill_mode == FillMode::Planar ? m_shortcuts_planar_fill : m_shortcuts_smart_fill;
        default: return {};
        }
    };

    GLGizmoUtils::render_tooltip_button(m_imgui, m_parent, get_shortcuts(), x, y);
}

void GLGizmoFuzzySkin::render_section_plane(float slider_left, float slider_width, float input_left, float input_width, float max_tooltip_width)
{
    const wxString tooltip = _L("Cuts the part open from the camera to paint hidden inner walls. Only changes the view.");
    float          percent = float(m_parent.get_section_view_ratio() * 100.);

    ImGui::AlignTextToFramePadding();
    m_imgui->text(m_desc.at("section_plane"));
    if (ImGui::IsItemHovered())
        m_imgui->tooltip(tooltip, max_tooltip_width);
    ImGui::SameLine(slider_left);
    ImGui::SetNextItemWidth(slider_width);
    bool changed = m_imgui->bbl_slider_float_style("##section_plane", &percent, 0.f, 100.f, "%.1f%%", 1.0f, true);
    if (ImGui::IsItemHovered())
        m_imgui->tooltip(tooltip, max_tooltip_width);
    ImGui::SameLine(input_left);
    ImGui::SetNextItemWidth(input_width);
    changed |= ImGui::BBLDragFloat("##section_plane_input", &percent, 1.f, 0.0f, 0.0f, "%.1f%%");
    if (changed) {
        // Each new cut faces the camera. It keeps its angle while it is open, to look at it from any side.
        if (!m_parent.is_section_view_active() && percent > 0.f)
            m_parent.align_section_view_to_camera();
        m_parent.set_section_view_ratio(percent / 100.);
    }

    ImGui::Dummy(ImVec2(0.f, 0.f));
    ImGui::SameLine(slider_left);
    m_imgui->disabled_begin(!m_parent.is_section_view_active());
    if (m_imgui->button(_L("Reset") + "##section_plane_reset"))
        m_parent.set_section_view_ratio(0.);
    m_imgui->disabled_end();
}

void GLGizmoFuzzySkin::on_render_input_window(float x, float y, float bottom_limit)
{
    ModelObject *mo = m_c->selection_info()->model_object();
    if (!mo)
        return;

    float  scale       = m_parent.get_scale();
    #ifdef WIN32
        int dpi = get_dpi_for_window(wxGetApp().GetTopWindow());
        scale *= (float) dpi / (float) DPI_DEFAULT;
    #endif // WIN32

    const float approx_height = m_imgui->scaled(22.f);
    y = std::min(y, bottom_limit - approx_height);
    //BBS: GUI refactor: move gizmo to the right
#if BBS_TOOLBAR_ON_TOP
    GizmoImguiSetNextWIndowPos(x, y, ImGuiCond_Always, 0.0f, 0.0f);
#else
    GizmoImguiSetNextWIndowPos(x, y, ImGuiCond_Always, 1.0f, 0.0f);
#endif
    //m_imgui->set_next_window_pos(x, y, ImGuiCond_Always);

    // BBS
    ImGuiWrapper::push_toolbar_style(m_parent.get_scale());
    float f_scale = m_parent.get_gizmos_manager().get_layout_scale();
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(6.0f, 4.0f * f_scale));

    GizmoImguiBegin(get_name(), ImGuiWindowFlags_NoMove | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoTitleBar);

    // First calculate width of all the texts that are could possibly be shown. We will decide set the dialog width based on that:
    const float space_size = m_imgui->get_style_scaling() * 8;
    const float cursor_slider_left     = std::max(m_imgui->calc_text_size(m_desc.at("cursor_size")).x, m_imgui->calc_text_size(m_desc.at("section_plane")).x) + m_imgui->scaled(1.5f);
    const float smart_fill_slider_left = std::max(m_imgui->calc_text_size(m_desc.at("smart_fill_angle")).x, m_imgui->calc_text_size(m_desc.at("planar_fill_offset")).x) + m_imgui->scaled(1.5f);

    const float cursor_type_radio_circle  = m_imgui->calc_text_size(m_desc["circle"]).x + m_imgui->scaled(2.5f);
    const float cursor_type_radio_pointer = m_imgui->calc_text_size(m_desc["pointer"]).x + m_imgui->scaled(2.5f);

    const float buttons_width        = m_imgui->scaled(0.5f);
    const float minimal_slider_width = m_imgui->scaled(4.f);

    const float tool_type_radio_left       = m_imgui->calc_text_size(m_desc["tool_type"]).x + m_imgui->scaled(1.f);
    const float tool_type_radio_brush      = m_imgui->calc_text_size(m_desc["tool_brush"]).x + m_imgui->scaled(2.5f);
    const float tool_type_radio_smart_fill = m_imgui->calc_text_size(m_desc["tool_smart_fill"]).x + m_imgui->scaled(2.5f);

    float caption_max    = 0.f;
    float total_text_max = 0.f;
    for (const std::string t : {"paint_zone", "erase_zone"}) {
        caption_max    = std::max(caption_max, m_imgui->calc_text_size(m_desc[t + "_caption"]).x);
        total_text_max = std::max(total_text_max, m_imgui->calc_text_size(m_desc[t]).x);
    }
    total_text_max += caption_max + m_imgui->scaled(1.f);
    caption_max    += m_imgui->scaled(1.f);

    const float sliders_left_width = std::max(smart_fill_slider_left, cursor_slider_left);
    const float slider_icon_width  = m_imgui->get_slider_icon_size().x;
    float window_width = minimal_slider_width + sliders_left_width + slider_icon_width;
    const float empty_button_width = m_imgui->calc_button_size("").x;

    window_width                   = std::max(window_width, total_text_max);
    window_width                   = std::max(window_width, cursor_type_radio_circle + cursor_type_radio_pointer);
    window_width                   = std::max(window_width, tool_type_radio_left + tool_type_radio_brush + tool_type_radio_smart_fill);
    window_width                   = std::max(window_width, 2.f * buttons_width + m_imgui->scaled(1.f));
    
    const float sliders_width = m_imgui->scaled(7.0f);
    const float drag_left_width = ImGui::GetStyle().WindowPadding.x + sliders_width - space_size;

    const float max_tooltip_width = ImGui::GetFontSize() * 20.0f;

    ImGui::AlignTextToFramePadding();
    m_imgui->text(m_desc["color"]);
    struct ZoneButton { EnforcerBlockerType zone; std::string label; const char *name; ColorRGBA color; Shortcut shortcut; };
    const ShortcutRegistry &shortcuts = wxGetApp().shortcuts();
    // The names are English for automation; the tooltips translate them.
    const std::array<ZoneButton, 4> zone_buttons = {{
        { EnforcerBlockerType::WALL_ZONE_GREEN, shortcuts.display(Shortcut::PaintZoneGreen), L("Green"), ZONE_GREEN, Shortcut::PaintZoneGreen },
        { EnforcerBlockerType::WALL_ZONE_BLUE, shortcuts.display(Shortcut::PaintZoneBlue), L("Blue"), ZONE_BLUE, Shortcut::PaintZoneBlue },
        { EnforcerBlockerType::WALL_ZONE_RED, shortcuts.display(Shortcut::PaintZoneRed), L("Red"), ZONE_RED, Shortcut::PaintZoneRed },
        { EnforcerBlockerType::NONE, _u8L("Eraser"), L("Eraser"), ColorRGBA::WHITE(), Shortcut::PaintZoneErase },
    }};
    for (size_t i = 0; i < zone_buttons.size(); ++i) {
        const ZoneButton &button = zone_buttons[i];
        if (i != 0)
            ImGui::SameLine(0.f, 7.f * scale);
        if (render_zone_button(button.zone, button.label, button.name, button.color, scale))
            select_zone(button.zone);
        if (ImGui::IsItemHovered())
            m_imgui->tooltip(shortcuts.with_key(_u8L(button.name), button.shortcut), max_tooltip_width);
    }
    const bool erasing = m_active_zone == EnforcerBlockerType::NONE;

    ImGui::AlignTextToFramePadding();
    m_imgui->text(m_desc["tool_type"]);

    std::array<wchar_t, 3> tool_ids;
    tool_ids = { ImGui::CircleButtonIcon, ImGui::TriangleButtonIcon, ImGui::FillButtonIcon };
    std::array<wchar_t, 3> icons;
    if (m_is_dark_mode)
        icons = { ImGui::CircleButtonDarkIcon, ImGui::TriangleButtonDarkIcon, ImGui::FillButtonDarkIcon };
    else
        icons = { ImGui::CircleButtonIcon, ImGui::TriangleButtonIcon, ImGui::FillButtonIcon };
    // English, as the tools are named for automation; the tooltips translate them.
    std::array<const char*, 3> tool_names = { L("Circle"), L("Triangle"), L("Fill") };
    for (int i = 0; i < tool_ids.size(); i++) {
        //std::string  str_label = std::string("");
        //std::wstring btn_name  = icons[i] + boost::nowide::widen(str_label);

        if (i != 0) ImGui::SameLine((empty_button_width + m_imgui->scaled(1.75f)) * i + m_imgui->scaled(1.5f));

        bool is_active = m_current_tool == tool_ids[i];
        ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.f);
        ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding  , 3.f * scale);
        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding   , ImVec2(4.f * scale, 4.f * scale));
        ImGui::PushStyleColor(ImGuiCol_Text         , ImVec4(1,1,1,1)); // ORCA Fixes icon rendered without colors while using Light theme
        ImGui::PushStyleColor(ImGuiCol_Button       , is_active ? ImVec4(0.f, .59f, .53f, .25f) : ImVec4(0,0,0,0));         // ORCA
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, is_active ? ImVec4(0.f, .59f, .53f, .25f) : ImVec4(.6f,.6f,.6f,.2f)); // ORCA
        ImGui::PushStyleColor(ImGuiCol_ButtonActive , is_active ? ImVec4(0.f, .59f, .53f, .30f) : ImVec4(0,0,0,0));         // ORCA
        ImGui::PushStyleColor(ImGuiCol_Border       , is_active ? ImGuiWrapper::COL_ORCA        : ImVec4(0,0,0,0));         // ORCA
        ImGui::PushStyleColor(ImGuiCol_BorderActive , is_active ? ImGuiWrapper::COL_ORCA        : ImVec4(0,0,0,0));         // ORCA matched color for fixing flicker on click
        bool btn_clicked = m_imgui->glyph_button(icons[i], ImVec2(16.f  * scale, 16.f  * scale), tool_names[i]); // ORCA glyph_button for fixing unequal paddings
        ImGui::PopStyleColor(6);
        ImGui::PopStyleVar(3);

        if (btn_clicked)
            select_tool(tool_ids[i]);

        if (ImGui::IsItemHovered()) {
            m_imgui->tooltip(_(tool_names[i]), max_tooltip_width);
        }
    }

    ImGui::Dummy(ImVec2(0.0f, ImGui::GetFontSize() * 0.1));

    if (m_current_tool == ImGui::CircleButtonIcon) {
        m_cursor_type = TriangleSelector::CursorType::CIRCLE;
        m_tool_type   = ToolType::BRUSH;

        ImGui::AlignTextToFramePadding();
        m_imgui->text(m_desc.at("cursor_size"));
        ImGui::SameLine(cursor_slider_left);
        ImGui::PushItemWidth(sliders_width);
        m_imgui->bbl_slider_float_style("##cursor_radius", &m_cursor_radius, CursorRadiusMin, CursorRadiusMax, "%.2f", 1.0f, true);
        ImGui::SameLine(drag_left_width + cursor_slider_left);
        ImGui::PushItemWidth(1.5 * slider_icon_width);
        ImGui::BBLDragFloat("##cursor_radius_input", &m_cursor_radius, 0.05f, 0.0f, 0.0f, "%.2f");

        render_ortho_switch(scale);
    } else if (m_current_tool == ImGui::TriangleButtonIcon) {
        m_cursor_type = TriangleSelector::CursorType::POINTER;
        m_tool_type   = ToolType::BRUSH;

        render_ortho_switch(scale);
    } else if (erasing) {
        // The eraser clears the whole connected area of one color, whatever the angle between its faces.
        assert(m_current_tool == ImGui::FillButtonIcon);
        m_cursor_type = TriangleSelector::CursorType::POINTER;
        m_tool_type   = ToolType::BUCKET_FILL;
        m_fill_mode   = FillMode::Connected;
    } else {
        assert(m_current_tool == ImGui::FillButtonIcon);
        m_cursor_type = TriangleSelector::CursorType::POINTER;
        m_tool_type   = ToolType::SMART_FILL;
        m_fill_mode   = m_color_fill_mode;

        render_fill_mode_switch(scale);
        m_color_fill_mode = m_fill_mode;
        if (m_fill_mode == FillMode::Smart) {
            ImGui::AlignTextToFramePadding();
            m_imgui->text(m_desc["smart_fill_angle"]);
            std::string format_str = std::string("%.f") + I18N::translate_utf8("°",
                                                                                "Face angle threshold,"
                                                                                "placed after the number with no whitespace in between.");
            ImGui::SameLine(sliders_left_width);
            ImGui::PushItemWidth(sliders_width);
            if (m_imgui->bbl_slider_float_style("##smart_fill_angle", &m_smart_fill_angle, SmartFillAngleMin, SmartFillAngleMax,
                                                format_str.data(), 1.0f, true))
                for (auto& triangle_selector : m_triangle_selectors) {
                    triangle_selector->seed_fill_unselect_all_triangles();
                    triangle_selector->request_update_render_data();
                }
            ImGui::SameLine(drag_left_width + sliders_left_width);
            ImGui::PushItemWidth(1.5 * slider_icon_width);
            ImGui::BBLDragFloat("##smart_fill_angle_input", &m_smart_fill_angle, 0.05f, 0.0f, 0.0f, "%.2f");
        } else if (m_fill_mode == FillMode::Planar) {
            render_planar_fill_options(m_desc["planar_fill_offset"], sliders_left_width, drag_left_width, sliders_width, slider_icon_width);
        }
    }

    // In line with the slider of the tool above.
    const float section_slider_left = m_tool_type == ToolType::SMART_FILL ? sliders_left_width : cursor_slider_left;
    render_section_plane(section_slider_left, sliders_width, drag_left_width + section_slider_left, 1.5f * slider_icon_width, max_tooltip_width);

    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    m_imgui->text_wrapped(m_desc["flat_faces"], cursor_slider_left + sliders_width + 1.5f * slider_icon_width);
    ImGui::PopStyleColor();

    ImGui::Separator();

    render_tooltip_button(x, y);

    ImGui::SameLine();
    m_imgui->disabled_begin(mo->is_wall_zone_painted() == false);
    if (m_imgui->button(m_desc.at("remove_all"))) {
        Plater::TakeSnapshot snapshot(wxGetApp().plater(), _u8L("Reset selection"), UndoRedo::SnapshotType::GizmoAction);
        int                  idx = -1;
        for (ModelVolume *mv : mo->volumes)
            if (mv->is_model_part()) {
                ++idx;
                m_triangle_selectors[idx]->reset();
                m_triangle_selectors[idx]->request_update_render_data(true);
            }

        update_model_object();
        m_parent.set_as_dirty();
    }
    m_imgui->disabled_end();

    ImGui::SameLine();
    GLGizmoUtils::begin_right_aligned_buttons({_L("Done")});
    if (m_imgui->button(_L("Done"))) {
        m_parent.reset_all_gizmos();
    }

    ImGui::PopStyleVar(1); // ImGuiStyleVar_FramePadding
    GizmoImguiEnd();

    // BBS
    ImGuiWrapper::pop_toolbar_style();
}

void GLGizmoFuzzySkin::update_model_object()
{
    bool         updated = false;
    ModelObject *mo      = m_c->selection_info()->model_object();
    int          idx     = -1;
    for (ModelVolume *mv : mo->volumes) {
        if (!mv->is_model_part())
            continue;

        ++idx;
        updated |= mv->wall_zone_facets.set(*m_triangle_selectors[idx]);
    }

    if (updated) {
        const ModelObjectPtrs &mos = wxGetApp().model().objects;
        wxGetApp().obj_list()->update_info_items(std::find(mos.begin(), mos.end(), mo) - mos.begin());

        m_parent.post_event(SimpleEvent(EVT_GLCANVAS_SCHEDULE_BACKGROUND_PROCESS));
    }
}

void GLGizmoFuzzySkin::update_from_model_object(bool first_update)
{
    wxBusyCursor wait;

    const ModelObject *mo = m_c->selection_info()->model_object();
    m_triangle_selectors.clear();

    int volume_id = -1;
    std::vector<ColorRGBA> ebt_colors;
    ebt_colors.push_back(GLVolume::NEUTRAL_COLOR);
    ebt_colors.push_back(ZONE_GREEN);
    ebt_colors.push_back(ZONE_BLUE);
    ebt_colors.push_back(ZONE_RED);
    for (const ModelVolume *mv : mo->volumes) {
        if (!mv->is_model_part())
            continue;

        ++volume_id;

        // This mesh does not account for the possible Z up SLA offset.
        const TriangleMesh* mesh = &mv->mesh();
        m_triangle_selectors.emplace_back(std::make_unique<TriangleSelectorPatch>(*mesh, ebt_colors));
        // Reset of TriangleSelector is done inside TriangleSelectorGUI's constructor, so we don't need it to perform it again in deserialize().
        // A state above the three zones in the file is reset to NONE.
        m_triangle_selectors.back()->deserialize(mv->wall_zone_facets.get_data(), false, EnforcerBlockerType::WALL_ZONE_RED);
        m_triangle_selectors.back()->request_update_render_data();
    }
    m_locked_trafos.clear();
    update_locked_facets();
}

PainterGizmoType GLGizmoFuzzySkin::get_painter_type() const
{
    return PainterGizmoType::FUZZY_SKIN;
}

wxString GLGizmoFuzzySkin::handle_snapshot_action_name(bool shift_down, GLGizmoPainterBase::Button button_down) const
{
    return shift_down || button_down == Button::Right || m_active_zone == EnforcerBlockerType::NONE ? _L("Erase zone") : _L("Paint zone");
}

} // namespace Slic3r::GUI
