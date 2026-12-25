# Textures

Unless listed below as generated or as our own photos, the images in this folder are material maps from [ambientCG](https://ambientcg.com),
released under **CC0 1.0 Universal** (public domain): https://docs.ambientcg.com/license/

Each material has three maps, all downscaled to 512 px on the longer side (JPEG):

- `<name>.jpg`: colour (albedo)
- `<name>_normal.jpg`: normal map, OpenGL convention (ambientCG `NormalGL`), for fine surface relief
- `<name>_rough.jpg`: roughness (ambientCG `Roughness`)

Source assets:

| File | ambientCG asset |
|------|-----------------|
| parquet.jpg | WoodFloor051 |
| plaster_wall.jpg | PaintedPlaster017 |
| plaster_ceiling.jpg | Plaster001 |
| chipboard.jpg | Chipboard005 |
| mesh_fabric.jpg | Fabric030 |
| gravel.jpg | Gravel043 |
| plastic.jpg | Plastic010 |
| brushed_metal.jpg | Metal012 |
| rubber.jpg | Rubber004 |
| carpet.jpg | Carpet016 |
| wood.jpg | Wood096 |
| leaves.jpg | ScatteredLeaves009 |
| fabric_light.jpg | Fabric086 |
| leather.jpg | Leather016 |
| paper.jpg | Paper001 |
| terracotta.jpg | Clay005 |
| soil.jpg | Ground048 |

Material variants (`<family>_<n>`), picked per object by seed:

| Family | 1 | 2 | 3 | 4 |
|--------|---|---|---|---|
| fabric | Fabric086 | Fabric087 | Fabric061 | Fabric082A |
| leather | Leather037 | Leather030 | Leather026 | |
| wood | Wood099 | Wood098 | Wood095 | Wood051 |
| plaster | PaintedPlaster017 | PaintedPlaster016 | PaintedPlaster015 | PaintedPlaster010 |
| concrete | Concrete049 | Concrete034 | Concrete046 | |
| metal | Metal064 | Metal049A | Metal055A | Metal032 |
| plastic | Plastic013A | Plastic006 | Plastic012A | Plastic010 |
| carpet | Carpet016 | Carpet012 | Carpet015 | Carpet014 |
| floor | WoodFloor051 | WoodFloor064 | WoodFloor043 | WoodFloor062 |

Generated images (`make_generated.py`, no third-party content): `screen_1.png` … `screen_3.png` (monitor / laptop
desktop content), `exit_sign.png` (running-man pictogram), `keyboard.png` (laptop keys), and the town / room set drawn in code:
`brick.png` (running-bond brick), `brick_english.png` (English-bond brick), `brick_flemish.png` (Flemish-style brick: stretcher + two headers per course), `roof_tile.png` (clay roof tile), `poster.png` (room poster), `tile_floor.png` (floor tile),
`grass.png`, `rug.png`, `stripes_red.png` (striped pillar), `hazard.png` (ramp), `balloon_1.png` … `balloon_3.png` (balloon gores),
`town_ground.png` (grass, sidewalk, roads and crossings of the town), `window_facade.png` (building window tile).

Images of the recycling plant (`make_plant.py`, drawn in code with Pillow and the Noto Sans CJK font, no third-party content): `sign_*.png`, `label_*.png`,
`walkway.jpg`, `bale_*.jpg`, `woven.jpg`, `bag_print.jpg`, `wire_mesh.png`, `plain_*` (cans, bottles and cartons of no real brand), `wall_panel.png` and `wall_panel_normal.png`.

`contact_shadow.png` and `contact_edge.png` (soft shadows where an object meets the floor or a wall) are drawn by `fetch_textures.sh` with ffmpeg.

`make_generated.py --maps` also draws the `_normal` and `_rough` maps of `brick*`, `roof_tile`, `tile_floor`, `grass`, `rug`, `town_ground`,
`window_facade` and `keyboard` (relief from the same shapes as the colour), of `cardboard_*` (drawn flutes and fibre, nothing from the
photo) and of `carpet_floor` (loop relief from our own photo). The other images have none: print, screens, signs and
smooth paint are flat and get one roughness value in the code (`include/srf_simulator/roughness.hpp`).

Our own photos (not CC0), cropped and downscaled by `examples/recycling-ws/simulator/assets/make_textures.py` of
[srf-examples](https://github.com/dooboostore-robotics/srf-examples) from the source photos in that folder:

| File | Used by | Photo |
|------|---------|-------|
| `carpet_floor.jpg` | floors (recycling maze, multi-control arena) | carpet floor of the test room |
| `acrylic_wall.jpg` | `AcrylicWall` | acrylic maze wall panel |
| `coca_cola_250ml_wrap.jpg` | `coca_cola_can.yaml` | Coca-Cola 250 ml can, front and back joined into one wrap |
| `coca_cola_250ml_lid.jpg`, `coca_cola_250ml_bottom.jpg` | `coca_cola_can.yaml` | lid and bottom of the same can |
| `pokemon_soda_220ml_wrap.png`, `pokemon_soda_220ml_bare_wrap.png` | `PokemonSodaBottle` | Pokémon Monster Ball soda 220 ml PET, labeled and bare (alpha = see-through plastic) |
| `choco_emong_190ml_front.jpg`, `choco_emong_190ml_side.jpg` | `EmongCarton` | Namyang Choco Emong 190 ml carton |
| `matcha_emong_190ml_front.jpg`, `matcha_emong_190ml_side.jpg` | `EmongCarton` | Namyang Matcha Emong 190 ml carton |
| `choco_emong_190ml_top.jpg`, `matcha_emong_190ml_top.jpg` | `EmongCarton` | top of the choco carton; the matcha one is the same photo with its hue changed |
| `emong_190ml_bottom.jpg` | `EmongCarton` | bottom of a milk carton |
| `cardboard_big.jpg`, `cardboard_side.jpg`, `cardboard_plain.jpg` | `CardboardBox` | corrugated box used as an obstacle |

`apriltag_36h11_30.png` … `_32.png` (`AprilTag`, `RecyclingBin`) are tag36h11 markers from the AprilTag family (BSD-licensed images, used as-is).

The product packaging shown in these photos and its trademarks belong to their owners. They are used only as simulator
textures so that training images from the simulator look like the real camera images.
