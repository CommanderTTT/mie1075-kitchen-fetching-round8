#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/env.bash"
# The inherited driver inventories these files before simulator startup.
mkdir -p -- "$TASK_ROOT/cache/gazebo/rendering" "$TASK_ROOT/cache/gazebo/sim/8" "$TASK_ROOT/cache/gazebo/sim/log" "$TASK_ROOT/temp/.X11-unix"
for name in gui.config server.config; do
    target="$TASK_ROOT/cache/gazebo/sim/8/$name"
    if [[ ! -e "$target" ]]; then cp -p -- "$TASK_ROOT/runtime/gazebo_config/$name" "$target"; fi
done
for name in auto_default.log rendering/ogre2.log; do
    target="$TASK_ROOT/cache/gazebo/$name"
    if [[ ! -e "$target" ]]; then touch -- "$target"; fi
done
exec unshare --user --map-root-user --mount -- /bin/bash -c '
    set -e
    mount --make-rprivate /
    mount --bind "$TASK_ROOT/cache/gazebo" "$HOME/.gz"
    mount --bind "$TASK_ROOT/temp" /tmp
    mount --bind /mnt/wslg/.X11-unix /tmp/.X11-unix
    export MIE1075_PRIVATE_ROOT="$TASK_ROOT"
    for destination in "$HOME/.gz" /tmp; do
        [[ "$(stat -c %d -- "$destination")" == "$(stat -c %d -- "$TASK_ROOT")" ]] || exit 65
    done
    exec "$@"
' mie1075-private-mounts "$@"
