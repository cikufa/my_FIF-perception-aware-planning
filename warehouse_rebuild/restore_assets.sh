#!/usr/bin/env bash
set -euo pipefail

: "${FIF_REPO:?Set FIF_REPO to the pinned FIF checkout}"
: "${FIF_ASSETS:?Set FIF_ASSETS to a directory on the guest Linux filesystem}"
mode="${1:-all}"
case "$mode" in
  maps|renderer|all) ;;
  *) echo "Usage: $0 [all|maps|renderer]" >&2; exit 2 ;;
esac
archives="$FIF_ASSETS/archives"
unpacked="$FIF_ASSETS/unpacked-verified"
mkdir -p "$archives" "$unpacked"

restore() {
  local archive="$1" group="$2" path="$archives/$1" stage
  local layout="$FIF_ASSETS/$archive.layout.txt"
  local marker="$unpacked/$group.sha256"
  if [[ ! -f "$path" ]]; then
    curl -fL --retry 3 -C - -o "$path.part" \
      "https://download.ifi.uzh.ch/rpg/web/datasets/FIF/$archive"
    mv "$path.part" "$path"
  fi
  if [[ -d "$unpacked/$group" ]]; then
    sha256sum -c "$marker"
    return
  fi
  sha256sum "$path" > "$FIF_ASSETS/$archive.sha256"
  case "$archive" in
    *.zip) unzip -tq "$path"; unzip -Z1 "$path" > "$layout" ;;
    *.tar.gz) gzip -t "$path"; tar -tzf "$path" > "$layout" ;;
  esac
  head -12 "$layout"
  if grep -Eq '(^/|(^|/)\.\.(/|$))' "$layout"; then
    echo "Unsafe archive entry in $layout" >&2
    exit 1
  fi
  stage="$(mktemp -d "$unpacked/.$group.XXXXXXXX")"
  case "$archive" in
    *.zip) unzip -q "$path" -d "$stage" ;;
    *.tar.gz) tar -xzf "$path" -C "$stage" ;;
  esac
  mv -T "$stage" "$unpacked/$group"
  cp "$FIF_ASSETS/$archive.sha256" "$marker"
}

unique_path() {
  local -a matches
  mapfile -t matches < <(find "$unpacked" -name "$1" -print)
  if [[ ${#matches[@]} -ne 1 ]]; then
    echo "Expected one $1 under $unpacked, found ${#matches[@]}" >&2
    return 1
  fi
  printf '%s\n' "${matches[0]}"
}

if [[ "$mode" != maps ]]; then
  restore warehouse_bin.zip renderer
  renderer="$(unique_path IsaacSimProject.sh)"
  printf 'export FIF_RENDERER=%q\n' "$(dirname "$renderer")" > "$FIF_ASSETS/renderer.env"
  cat "$FIF_ASSETS/renderer.env"
fi

if [[ "$mode" != renderer ]]; then
  restore FIF_warehouse_data.tar.gz maps
  restore warehouse_base_colmap_models.tar.gz models
  exp="$FIF_REPO/act_map_exp/exp_data"
  depth_dir="$(unique_path warehouse_depth_and_landmarks)"
  esdf_dir="$(unique_path warehouse_voxblox)"
  fif_dir="$(unique_path warehouse_FIF)"
  test -s "$depth_dir/depthmap.proto"
  test -s "$esdf_dir/tsdf_esdf_max10.vxblx"
  for dataset in r1_a30 r2_a20; do
    case "$dataset" in r1_a30) count=1445 ;; r2_a20) count=3470 ;; esac
    for stem in warehouse_points3D warehouse_view_dirs; do
      awk -v expected="$count" '
        NF && $1 !~ /^#/ { if (NF != 3) exit 2; ++n }
        END { if (n != expected) exit 1 }
      ' "$depth_dir/${stem}_${dataset}.txt"
    done
    for variant in gp_info gp_trace quad_info quad_trace; do
      layer="$fif_dir/${variant}_${dataset}"
      test -s "$layer/occ_layer.protobuf"
      test -s "$layer/${variant}_layer.protobuf"
    done
    reference="$(unique_path "warehouse_base_model_$dataset")"
    for file in database.db sparse/0/cameras.bin sparse/0/images.bin sparse/0/points3D.bin; do
      test -s "$reference/$file"
    done
    python3 - "$reference/database.db" <<'PYSQL'
import sqlite3
import sys
from pathlib import Path
with sqlite3.connect(Path(sys.argv[1]).resolve().as_uri() + "?mode=ro", uri=True) as db:
    result = db.execute("PRAGMA quick_check").fetchone()
    if result != ("ok",):
        raise SystemExit("SQLite quick_check failed: {}".format(result))
PYSQL
    test -d "$reference/images"
  done

  names=(warehouse_depth_and_landmarks warehouse_voxblox warehouse_FIF warehouse_cam
         warehouse_base_model_r1_a30 warehouse_base_model_r2_a20)
  targets=()
  for name in "${names[@]}"; do
    target="$(unique_path "$name")"
    targets+=("$target")
    if [[ -e "$exp/$name" || -L "$exp/$name" ]]; then
      if [[ "$(readlink -f "$exp/$name")" != "$target" ]]; then
        echo "Existing asset path $exp/$name points elsewhere. Verify its provenance." >&2
        exit 1
      fi
    fi
  done
  for index in "${!names[@]}"; do
    link="$exp/${names[index]}"
    [[ -L "$link" ]] || ln -sT "${targets[index]}" "$link"
  done
fi

if [[ -f "$unpacked/renderer.sha256" && -f "$unpacked/maps.sha256" && -f "$unpacked/models.sha256" ]]; then
  cat "$unpacked/"{renderer,maps,models}.sha256 > "$FIF_ASSETS/SHA256SUMS"
fi
