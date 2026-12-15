# 3DKGslicer

3DKGslicer is a modified version of **OrcaSlicer** (https://github.com/OrcaSlicer/OrcaSlicer), which is
based on Bambu Studio, PrusaSlicer and Slic3r.

- Licence: GNU Affero General Public License v3.0 (see `LICENSE.txt`). The original copyright notices and
  the licence text of OrcaSlicer and its predecessors stay unchanged and must be kept in every copy.
- Warranty: none. This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY.
- Source code of this version: https://github.com/mostub/orcaslicer
- This is not the official OrcaSlicer and is not supported by the OrcaSlicer project.

## Changes compared to OrcaSlicer

- New G-code flavor "Beckhoffcode" (default): exported G-code is reduced to G90, M82, G1/G2/G3 and M30.
- Overhang speed thresholds are relative to the layer height.
- New name, logo and icons; own data directory.
- Build workaround for the 4 GB library limit on Windows.

The 3DKG logo is not part of the AGPL-licensed code. It belongs to its owner and may not be reused
without permission.
