#ifndef slic3r_GLGizmoFuzzySkin_hpp_
#define slic3r_GLGizmoFuzzySkin_hpp_

#include "GLGizmoPainterBase.hpp"

#include "slic3r/GUI/I18N.hpp"
#include "slic3r/GUI/Gizmos/GLGizmoBase.hpp"
#include <string>
#include <wx/string.h>
#include "libslic3r/Color.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/TriangleSelector.hpp"
#include "slic3r/GUI/Shortcuts.hpp"
#include <map>
#include <vector>
#include <utility>

namespace Slic3r::GUI {

// Paints the wall zones green, blue and red. Its toolbar id and gizmo type keep the name of the fuzzy skin painting that was here
// before, so that saved toolbar layouts still find it.
class GLGizmoFuzzySkin : public GLGizmoPainterBase
{
public:
    GLGizmoFuzzySkin(GLCanvas3D& parent, const std::string& icon_filename, unsigned int sprite_id);

    void render_painter_gizmo() override;
    bool on_tool_shortcut(Shortcut shortcut) override;

protected:
    void        on_render_input_window(float x, float y, float bottom_limit) override;
    std::string on_get_name() const override;

    void render_tooltip_button(float x, float y);

    wxString handle_snapshot_action_name(bool shift_down, Button button_down) const override;

    std::string get_gizmo_entering_text() const override { return _u8L("Entering Wall zone painting"); }
    std::string get_gizmo_leaving_text() const override { return _u8L("Leaving Wall zone painting"); }
    std::string get_action_snapshot_name() const override { return _u8L("Wall zone painting editing"); }

    EnforcerBlockerType get_left_button_state_type() const override { return m_active_zone; }
    EnforcerBlockerType get_right_button_state_type() const override { return EnforcerBlockerType::NONE; }
    bool                is_cut_open() const override;

    // BBS
    wchar_t                           m_current_tool = 0;
    // The zone the left mouse button paints, NONE for the eraser.
    EnforcerBlockerType               m_active_zone  = EnforcerBlockerType::WALL_ZONE_GREEN;
    // The fill mode of the colors. The eraser always fills Connected.
    FillMode                          m_color_fill_mode = FillMode::Smart;

private:
    bool on_init() override;

    void update_model_object() override;
    void update_from_model_object(bool first_update) override;

    void select_tool(wchar_t tool);
    // The section view of the canvas, which cuts the part open to paint its inner walls.
    void render_section_plane(float slider_left, float slider_width, float input_left, float input_width, float max_tooltip_width);
    void select_zone(EnforcerBlockerType zone);
    void clear_fill_preview();
    // Draws one button of the color row, true when it was clicked.
    bool render_zone_button(EnforcerBlockerType zone, const std::string &label, const std::string &name, const ColorRGBA &color, float scale);
    // Locks the faces that are too flat to be painted, again when a part was turned.
    void update_locked_facets();

    void             on_opening() override {}
    void             on_shutdown() override;
    PainterGizmoType get_painter_type() const override;

    // Placement of each selector's part its locked facets were computed for.
    std::vector<Transform3d> m_locked_trafos;

    // This map holds all translated description texts, so they can be easily referenced during layout calculations
    // etc. When language changes, GUI is recreated, and this class constructed again, so the change takes effect.
    std::map<std::string, wxString> m_desc;

    // Contains all shortcuts in the format of {shortcut, description}, e.g. {alt + _L("Left mouse button"), _L("Part_selection")}
    std::vector<std::pair<wxString, wxString>> m_shortcuts_brush;
    // Contains all shortcuts in the format of {shortcut, description}, e.g. {alt + _L("Left mouse button"), _L("Part_selection")}
    std::vector<std::pair<wxString, wxString>> m_shortcuts_triangle;
    // Contains all shortcuts in the format of {shortcut, description}, e.g. {alt + _L("Left mouse button"), _L("Part_selection")}
    std::vector<std::pair<wxString, wxString>> m_shortcuts_smart_fill;
    std::vector<std::pair<wxString, wxString>> m_shortcuts_planar_fill; // ORCA
};

} // namespace Slic3r::GUI

#endif // slic3r_GLGizmoFuzzySkin_hpp_
