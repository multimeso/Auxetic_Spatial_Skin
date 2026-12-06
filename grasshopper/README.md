# Active-unit layout study (Rhino / Grasshopper)

This Grasshopper definition checks where to place the active (motorised) units in the auxetic skin and which panels can stay passive. It compares three layouts: one active unit (Type A) and two arrangements of three active units (Types B and C). It then simulates how the passive panels follow the active ones.

![Layout types](images/01_layout_types.png)

| Layout | Active units |
|---|---|
| Type A | 1 |
| Type B | 3 |
| Type C | 3 |

## Requirements

- Rhino 8 with Grasshopper. The file was saved in Grasshopper 8.23 and uses Python 3 script components, which need Rhino 8.
- Kangaroo 2, which ships with Rhino 8 (used for the physics simulation).

## Files

| File | Contents |
|---|---|
| `active_unit_layout.gh` | The Grasshopper definition |
| `scripts/` | Readable copies of the Python components, with English comments (reference only; the code runs from inside the `.gh`) |
| `images/` | Screenshots used in this README |

The four scripts are:

| Script | Purpose |
|---|---|
| `star_lattice.py` | Generates the star-shaped lattice: green and blue hinge points, outer apexes and the triangular panels, with duplicates removed |
| `three_arm_lines.py` | Draws the three short arms (at 60°, 180° and 300°) that set each unit's opening. The definition has two identical copies. |
| `panel_pairs_fixed.py` | Builds neighbouring panel pairs for the 24-panel layout from a hard-coded adjacency table |
| `panel_pairs_input.py` | Same as above, with the adjacency table supplied as an input |

## Using the definition

### 1. Initial openness

The **initial openness** slider sets the length of the short red lines between panels, which sets how far open the skin starts.

![Initial openness](images/02_initial_openness.png)

### 2. Choose the active units

The panels in the red box decide which units are active. The units are then connected in batches according to Type A, B or C.

![Active-unit selection](images/03_active_unit_selection.png)

### 3. Control openness

Each active unit's openness can be set individually. In the preview, each coloured hinge marks one active unit.

![Openness preview](images/04_openness_preview.png)

![Openness controls](images/05_openness_controls.png)

### 4. Display mode

There are two display groups: one for the three-active-unit layouts and one for the one-active-unit layout.

![Display mode](images/06_display_mode.png)

## Simulating each layout

To switch layouts, enable or disable the groups as shown in each screenshot. In Grasshopper, select the components and press Ctrl+E to enable them or Ctrl+D to disable them.

### Type A

Enable the components in the red box and disable the ones in the blue box.

![Simulating Type A](images/07_simulate_type_a.png)

### Types B and C

Enable the components in the red box and disable the ones in the blue box.

![Simulating Types B and C](images/08_simulate_type_b_c.png)

#### Selecting and connecting a Type B active unit

![Type B inputs](images/09_type_b_inputs.png)

#### Selecting and connecting a Type C active unit

![Type C inputs](images/10_type_c_inputs.png)
