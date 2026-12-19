#!/usr/bin/env bash
# Re-download every material in this folder from ambientCG (CC0) and rebuild the 512 px JPEGs.
#   ./fetch_textures.sh [download-dir]   (default: ./.downloads, not committed)
# Each material gives <name>.jpg (colour), <name>_normal.jpg (NormalGL), <name>_rough.jpg (roughness).
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
dl="${1:-$here/.downloads}"
mkdir -p "$dl"
resize() {  # src dst quality
  if command -v sips >/dev/null; then sips -s format jpeg -s formatOptions "$3" -Z 512 "$1" --out "$2" >/dev/null
  else ffmpeg -loglevel error -y -i "$1" -vf "scale='min(512,iw)':-1" -q:v 3 "$2"; fi
}
fetch() {  # asset name
  local id="$1" name="$2"
  if [ ! -f "$dl/$id/${id}_1K-JPG_Color.jpg" ]; then
    mkdir -p "$dl/$id"
    curl -sL --max-time 120 -o "$dl/$id/a.zip" "https://ambientcg.com/get?file=${id}_1K-JPG.zip"
    (cd "$dl/$id" && unzip -o -q a.zip '*_Color.jpg' '*_NormalGL.jpg' '*_Roughness.jpg' && rm -f a.zip)
  fi
  resize "$dl/$id/${id}_1K-JPG_Color.jpg" "$here/$name.jpg" 80
  resize "$dl/$id/${id}_1K-JPG_NormalGL.jpg" "$here/${name}_normal.jpg" 82
  resize "$dl/$id/${id}_1K-JPG_Roughness.jpg" "$here/${name}_rough.jpg" 78
  echo "$name <- $id"
}
while read -r id name; do [ -n "$id" ] && fetch "$id" "$name"; done <<'LIST'
WoodFloor051 parquet
PaintedPlaster017 plaster_wall
Plaster001 plaster_ceiling
Chipboard005 chipboard
Fabric030 mesh_fabric
Gravel043 gravel
Plastic010 plastic
Metal012 brushed_metal
Rubber004 rubber
Carpet016 carpet
Wood096 wood
ScatteredLeaves009 leaves
Fabric086 fabric_light
Leather016 leather
Fabric086 fabric_1
Fabric087 fabric_2
Fabric061 fabric_3
Fabric082A fabric_4
Leather037 leather_1
Leather030 leather_2
Leather026 leather_3
Wood099 wood_1
Wood098 wood_2
Wood095 wood_3
Wood051 wood_4
PaintedPlaster017 plaster_1
PaintedPlaster016 plaster_2
PaintedPlaster015 plaster_3
PaintedPlaster010 plaster_4
Concrete049 concrete_1
Concrete034 concrete_2
Concrete046 concrete_3
Metal064 metal_1
Metal049A metal_2
Metal055A metal_3
Metal032 metal_4
Plastic013A plastic_1
Plastic006 plastic_2
Plastic012A plastic_3
Plastic010 plastic_4
Carpet016 carpet_1
Carpet012 carpet_2
Carpet015 carpet_3
Carpet014 carpet_4
WoodFloor051 floor_1
WoodFloor064 floor_2
WoodFloor043 floor_3
WoodFloor062 floor_4
Paper001 paper
Clay005 terracotta
Ground048 soil
LIST
# Contact-shadow gradients (generated, not downloaded)
ffmpeg -loglevel error -y -f lavfi -i "color=c=white:s=256x256,format=gray" -vf "geq=lum='255*clip(0.18+0.82*pow(min(1\,hypot(X-128\,Y-128)/128)\,1.4)\,0\,1)'" -frames:v 1 "$here/contact_shadow.png"
ffmpeg -loglevel error -y -f lavfi -i "color=c=white:s=64x256,format=gray" -vf "geq=lum='255*clip(0.3+0.7*pow(abs(Y-128)/128\,1.2)\,0\,1)'" -frames:v 1 "$here/contact_edge.png"
