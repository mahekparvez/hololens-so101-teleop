#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
target=.deps/SO-ARM100
revision=141aea7bcac2744d92998e30268c413202a56f96
if [ ! -d "$target/.git" ]; then
    mkdir -p "$target"
    git -C "$target" init -q
    git -C "$target" remote add origin https://github.com/TheRobotStudio/SO-ARM100.git
fi
git -C "$target" sparse-checkout set Simulation/SO101
git -C "$target" fetch --depth 1 --filter=blob:none origin "$revision"
git -C "$target" checkout --detach "$revision"
