#!/usr/bin/env bash
# Build against the staged VM libraries without replacing the legacy PIVOT binary.
set -euo pipefail
source "$HOME/fov_ws/warehouse.env"
cd "$FIF_REPO"
src="$PIVOT_REPO/Manifold_cpp"
build="$HOME/fov_ws/Manifold_cpp-release"
out="$FIF_REPO/.actloc/bin"
staged="$HOME/fov_ws/tools/bionic-root/usr"
lib="$staged/lib/x86_64-linux-gnu"
mkdir -p "$out"
flags=(-std=gnu++14 -O3 -DNDEBUG -Iact_map/include -Ithird_party/rpg_common/include
       -Ithird_party/rpg_vi_utils/include -I"$FIF_CATKIN/src/minkindr/minkindr/include"
       -isystem "$staged/include/eigen3" -idirafter "$staged/include"
       -L"$lib" -L"$FIF_CATKIN/devel/lib" -Wl,--disable-new-dtags,-rpath,"$lib:$staged/lib:$FIF_CATKIN/devel/lib")
libs=(-lopencv_core -lprotobuf -lpthread -lglog -lgflags)
g++ "${flags[@]}" -DFOV_HAVE_ACT_MAP_DEPTHMAP=1 -I"$build" \
    -I"$src"/{point_cloud_data_loader,trajectory_optimization_on_manifold,monte_carlo,experiment_manager,manifold} \
    "$src/trajectory_test.cpp" "$build/libfov_act_map_depthmap.a" "${libs[@]}" -o "$out/pivot_pointing"
g++ "${flags[@]}" -I"$FIF_CATKIN/build/act_map" warehouse_rebuild/pointing/field.cpp \
    -lact_map -lact_map_proto -lrpg_vi_utils -lrpg_common "${libs[@]}" -o "$out/fif_field"
