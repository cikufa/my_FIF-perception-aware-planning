#!/usr/bin/env bash
set -eo pipefail
source "$HOME/fov_ws/warehouse.env"
cd "$FIF_REPO"
pcdir="$FIF_HANDOFF/pc"
out="$FIF_REPO/.actloc/pc"
build="$HOME/fov_ws/Manifold_cpp-release"
staged="$HOME/fov_ws/tools/bionic-root/usr"
lib="$staged/lib/x86_64-linux-gnu"
mkdir -p "$out"
rev=f2e154b515f500d005be5571b56b9a1fa3c22d01
git -C "$PIVOT_REPO" archive "$rev" Manifold_cpp/{trajectory_test.cpp,trajectory_optimization_on_manifold,point_cloud_data_loader,monte_carlo,manifold} | tar -x -C "$out"
src="$out/Manifold_cpp"
cp "$src/trajectory_optimization_on_manifold/trajectory_optimizer_copy.h" "$src/"
patch -F0 -d "$src" -p0 < "$pcdir/pivot.patch"
g++ -std=gnu++14 -O3 -DNDEBUG -Iact_map/include -Ithird_party/rpg_common/include \
    -Ithird_party/rpg_vi_utils/include -I"$FIF_CATKIN/src/minkindr/minkindr/include" \
    -isystem "$staged/include/eigen3" -idirafter "$staged/include" \
    -L"$lib" -L"$FIF_CATKIN/devel/lib" -Wl,--disable-new-dtags,-rpath,"$lib:$staged/lib:$FIF_CATKIN/devel/lib" \
    -DFOV_HAVE_ACT_MAP_DEPTHMAP=1 -I"$build" -I"$pcdir" -I"$src" \
    -I"$src"/{point_cloud_data_loader,trajectory_optimization_on_manifold,monte_carlo,experiment_manager,manifold} \
    "$src/trajectory_test.cpp" "$build/libfov_act_map_depthmap.a" \
    -lopencv_core -lprotobuf -lpthread -lglog -lgflags -o "$out/pc_planner"
