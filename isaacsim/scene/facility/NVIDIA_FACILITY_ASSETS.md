# Official NVIDIA facility assets

Downloaded from NVIDIA's public Omniverse content server. Original USDs and
textures are unmodified; scene placement and physics overrides live in the
facility layer. Built-in MDL modules are supplied by the installed Isaac Sim.

| Local directory | Official source (under `Assets/`) |
|---|---|
| `props/nvidia_conveyor` | `Isaac/5.1/Isaac/Props/Conveyors/ConveyorBelt_A06.usd` |
| `robots/nvidia_fanuc` | `Isaac/6.0/Isaac/Robots/Fanuc/m900ib280/m900ib280.usd` |
| `robots/nvidia_forklift` | `Isaac/5.1/Isaac/Robots/IsaacSim/ForkliftB/forklift_b.usd` |
| `props/nvidia_water_tank` | `simready_content/common_assets/props/stainlesssteelibctank_a01/stainlesssteelibctank_a01.usd` |
| `materials/nvidia_base` | `Isaac/5.1/NVIDIA/Materials/Base/` — `Masonry/Concrete_Formed`, `Concrete_Polished`, `Concrete_Smooth`, `Metals/Steel_Stainless`, `Steel_Carbon`, `Miscellaneous/Paint_Satin` (MDL + textures) |
| `props/nvidia_warehouse` | `Isaac/5.1/Isaac/Environments/Simple_Warehouse/Props/SM_LampCeilingA_04.usd` with its `Materials/` MDL modules and textures |
| `props/nvidia_office` | `Isaac/5.1/Isaac/Environments/Office/Props/SM_AirShaft_1m.usd`, `SM_AirShaft_6m.usd`, `SM_AirShaft_corner.usd`, `SM_AirShaft_cross_1m.usd` with their `Materials/` (the corner module is cached but not placed) |
| `props/nvidia_warehouse_modular` | `Isaac/5.1/NVIDIA/Assets/DigitalTwin/Assets/Warehouse/Modular/Warehouse_A/Warehouse_A01_CeilIngVentilation01_01.usd`, `..02_01.usd` with `.SubUSDs/` and `DigitalTwin/Materials/Base` |

Two asset-path strings inside the ventilation files (`.SubUSDs/opaque__metal__steel_b_warehouse_a.usd`,
`.SubUSDs/opaque__plastic__glossy_white_a_warehouse_a.usd`) point at files NVIDIA never published.
They are not composition arcs; the cache script reports and skips them.

Server: https://omniverse-content-production.s3-us-west-2.amazonaws.com/

The FANUC asset is listed under NVIDIA's 3D Content Sharing Agreement.
Retain the source asset notices and applicable NVIDIA content licensing terms.
The procedural drum is the existing project asset, not NVIDIA content.

References:

- https://docs.isaacsim.omniverse.nvidia.com/6.0.0/assets/usd_assets_robots.html
- https://docs.isaacsim.omniverse.nvidia.com/5.1.0/assets/usd_assets_robots.html
- https://docs.isaacsim.omniverse.nvidia.com/5.1.0/digital_twin/warehouse_logistics/ext_isaacsim_asset_gen_conveyor.html
- https://docs.omniverse.nvidia.com/usd/latest/usd_content_samples/downloadable_packs.html

To restore missing dependencies, run `isaacsim/scene/facility/cache_facility_assets.py` with
Isaac Sim's Python launcher (`~/isaacsim/python.sh`).
The native water tank is cached separately by `isaacsim/scene/facility/cache_water_tank.py`,
including relative MDL implementation imports. Its original USD dimensions are
1.26502 x 1.11205 x 1.29673 metres. The source URL, asset catalog, dimensions and
file hashes are recorded in `props/nvidia_water_tank/SOURCE.json`.
