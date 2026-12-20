# Extruder options in the process

In this build the nozzle, extruder offset, retraction and Z-hop options belong to the
process preset. The printer has no Extruder page; the process tab has one. The options are those of
`Preset::process_extruder_options()`, which keeps their old names and holds them for extruder 1. The
printable area, height and collision volumes of an extruder stay with the printer: they describe the bed of
a printer of two extruders.

## Two owners, one winner

The options stay in the printer's option list too. Old printer files hold them, and many places in the GUI
read them from the printer preset, so dropping them there would leave those readers without a value. The
printer keeps them as a hidden fallback; it never shows or edits them.

Wherever a printer and a process configuration are merged, the process value wins:
`PresetBundle::apply_process_extruder_values()` copies the process values over the printer's. `full_config()`
and `Plater::on_config_change()` call it. For a printer of several extruders, the process value replaces
extruder 1 only.

## Process presets that never had them

A process preset follows the printer as long as it has never saved these options: system and default
presets, and user presets whose file (or user parent) does not hold `nozzle_diameter`
(`Preset::extruder_values_from_printer`). `PresetBundle::update_process_extruder_values()`, run by
`update_compatible()`, copies the selected printer's values into them, so they behave as they did when the
printer owned the options. In the edited copy of the selected preset, it keeps what the user changed.

Saving a process preset always writes these options, even where they equal the parent's, and clears the
flag. From then on the preset keeps its own values whatever printer is selected.

## Projects

A project's configuration holds one value of each option. Loading it, the process takes the project's
values. The printer takes the values of its own local preset instead, so a project whose process changed
them does not load the printer as modified.

An option the project's process did not change, by the project's list of settings that differ from the system
preset, came from the printer: every project saved before the process owned these options has its printer's
values there. A local process that holds its own values keeps them for such an option, so an old project neither
overrides a saved process value nor loads the process as modified. A process that follows the printer takes the
project's value, which is the printer's.

## Layer height limits

The printer has no layer height limits, and a layer may be higher than the nozzle diameter. `min_layer_height` and
`max_layer_height` stay in `Preset::process_extruder_options()` and in the configuration, so that older projects and
profiles load, but no field shows them and nothing reads them. Where slicing needs bounds, for a variable layer
height, support layers and the prime tower, it takes the defaults the options had when left at 0: 0.07 mm and three
quarters of the nozzle diameter (`Slicing.cpp`), and `SlicingParameters::create_from_config()` widens both to the
layer height set. A height range takes any layer height from 0.01 mm, the smallest the slicer takes; a layer height
of 0 is set to it.
A line may also be narrower than a layer is tall, a bridge as well: `Print::validate()` refuses only a line wider
than five nozzle diameters, or a bridge wider than the nozzle. The flow model works down to a line of about 0.21
times the layer height, where its spacing reaches 0 (`Flow::rounded_rectangle_extrusion_spacing()`); a narrower
one stops the slice with the flow error.
