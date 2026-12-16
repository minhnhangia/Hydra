# hydra_visualizer_rviz

RViz panel **Scene Graph View** (`hydra_visualizer_rviz/DsgViewPanel`) for `hydra_visualizer`.
Preset, layout, floors and camera are rows on top (the selected layout and floors highlighted);
mesh and layer details are in the *Mesh* and *Layers* tabs; ⚙ sets the visualizer namespace.
`test_panel_render` builds it offscreen (`PANEL_PNG=/tmp/p.png` saves pictures of it).

| Control | What it changes |
|---|---|
| Layout: Above mesh / In mesh / Exploded | `view.layout`: layers lifted by their `z_offset_scale` (Hydra's default); every node inside the mesh at a fixed height above its floor; the same with the storeys pulled apart (`explode_gap_m`) |
| Mesh tab: opacity, colour, cut away above | `view.mesh_alpha` (vertex alpha; `kimera_pgmo_rviz` blends as soon as it is < 1), `view.mesh_color`: mesh colours, semantic, by floor, by room (nearest place's room), grey |
| Floors (one toggle each, All) | `view.floors` (shown floors; mesh cropped to their height bands, nodes filtered); cut away above: `view.cutaway_m` (mesh faces higher than this above their floor hidden) |
| Layers tab: layers, labels, hierarchy edges | `scene_graph_layer<k>.visualize`, `.text.draw`, `scene_graph_interlayer_*.draw` |
| Node size | `view.node_scale` (all node, edge, label sizes) |
| Presets | `presets/*.yaml`, plus the panel's `Preset Directory` (saved in the `.rviz` file) |
| Camera | RViz Orbit view framing the building or the selected floor, oblique or from above |

The panel holds no state of its own: it writes the visualizer's dynamic configs through
`<ns>/<key>/set` (`config_utilities_msgs/SetConfig`, partial YAML) and follows the latched
`<ns>/<key>/get` topics and `<ns>/view_info` (floors, bounds, layers). The same settings work
without the panel:

```bash
ros2 service call /hydra_dsg_visualizer/view/set config_utilities_msgs/srv/SetConfig \
  "{data: '{layout: in_mesh, mesh_alpha: 0.3, floors: [F2], cutaway_m: 1.8}'}"
```

Floor-aware settings need a graph with a FLOORS layer (the `floors` fork); without one the
layouts, floor filter and cutaway change nothing.

## Presets

```yaml
name: Floor plan                     # shown in the panel
description: One line of help.
view: {layout: in_mesh, mesh_alpha: 0.8, floors: current, cutaway_m: 1.8}  # partial `view`
layers: {"6": false, "4": true, "2p*": false}   # visualize per layer key; * = prefix
labels: true                          # optional
interlayer: true                      # optional (restores each edge type's start setting)
camera: floor_top                     # optional: building | building_top | floor | floor_top
```

`floors: current` keeps the panel's floor choice (the lowest floor when all are shown).

## Tests

`test_hydra_visualizer_rviz` covers the Qt-free logic (`panel_model`); `test_panel_loading`
loads the installed plugin through pluginlib, as RViz does, offscreen.
