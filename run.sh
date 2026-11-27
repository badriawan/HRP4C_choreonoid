#!/usr/bin/env bash
set -euo pipefail

folder=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
image=${HRP4C_IRSL_IMAGE:-repo.irsl.eiiris.tut.ac.jp/irsl_system:24.04_one}
graphics_runtime=${HRP4C_DOCKER_RUNTIME:-nvidia}
mode=${1:-}

case "$mode" in
    export|build|replay|hold|track|box|gui|browser|browser-stop) shift ;;
    *) printf 'Usage: bash %s {export|build|replay|hold|track|box|gui|browser|browser-stop} [project.cnoid]\n' "$0" >&2; exit 2 ;;
esac

if [[ $mode == browser || $mode == browser-stop ]]; then
    compose=(docker compose --project-name hrp4c-browser --file "$folder/compose.browser.yaml")
    if [[ $mode == browser-stop ]]; then
        exec "${compose[@]}" down
    fi
    export HRP4C_IRSL_IMAGE=$image
    export HRP4C_BROWSER_UID=$(id -u) HRP4C_BROWSER_GID=$(id -g)
    export HRP4C_BROWSER_PROJECT=${1:-replay.cnoid}
    export HRP4C_BROWSER_PORT=${HRP4C_BROWSER_PORT:-9999}
    if [[ ! -f $folder/$HRP4C_BROWSER_PROJECT ]]; then
        printf 'Project file not found in %s: %s\n' "$folder" "$HRP4C_BROWSER_PROJECT" >&2
        exit 2
    fi
    "${compose[@]}" up --detach --wait --wait-timeout 40
    printf 'Choreonoid: http://127.0.0.1:%s/vnc.html?autoconnect=1&resize=scale\n' "$HRP4C_BROWSER_PORT"
    exit
fi

docker_options=(--rm --user "$(id -u):$(id -g)" --entrypoint /bin/bash
    --mount "type=bind,src=$folder,dst=/userdir" --workdir /userdir)
if [[ $mode != export && $mode != build ]]; then
    xauthority=${XAUTHORITY:-$HOME/.Xauthority}
    if [[ -z ${DISPLAY:-} || ! -r $xauthority ]]; then
        printf 'A local X11 display and readable Xauthority file are required.\n' >&2
        exit 2
    fi
    docker_options+=(--mount "type=bind,src=$xauthority,dst=/tmp/xauthority,readonly"
        --mount type=bind,src=/tmp/.X11-unix,dst=/tmp/.X11-unix,readonly
        -e DISPLAY -e XAUTHORITY=/tmp/xauthority -e QT_X11_NO_MITSHM=1)
    case "$mode:$graphics_runtime" in
        gui:nvidia) docker_options+=(--runtime=nvidia -e NVIDIA_VISIBLE_DEVICES=all
                        -e NVIDIA_DRIVER_CAPABILITIES=graphics,display,utility -e LIBGL_ALWAYS_SOFTWARE=0) ;;
        gui:*) docker_options+=(--runtime="$graphics_runtime" -e LIBGL_ALWAYS_SOFTWARE=1) ;;
        *) docker_options+=(-e LIBGL_ALWAYS_SOFTWARE=1) ;;
    esac
else
    docker_options+=(-e QT_QPA_PLATFORM=offscreen)
fi

docker run "${docker_options[@]}" "$image" -c '
    set -eo pipefail
    stage=$1
    project=${2:-replay.cnoid}
    set --
    export HOME=$(mktemp -d)
    source /choreonoid_ws/install/setup.bash
    case "$stage" in
        export) exec python3 export_motion.py ;;
        build) cmake --fresh -S . -B .build -DCMAKE_BUILD_TYPE=Release
               exec cmake --build .build --parallel 2 ;;
        gui) exec choreonoid --project "$project" ;;
        *) export HRP4C_STAGE=$stage
           HRP4C_PHASE=prepare timeout -k 5s 90s choreonoid --python "$PWD/run_stage.py"
           export QT_QPA_PLATFORM=offscreen
           exec timeout -k 5s 90s choreonoid --no-window --project "$PWD/$stage.cnoid" --python "$PWD/run_stage.py" ;;
    esac
' run "$mode" "$@"
