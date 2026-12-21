#!/bin/sh
# SPDX-License-Identifier: Apache-2.0
# Optional, source-only client of the already running ROS 2 stack.
set -eu
base=$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd -P)
export PYTHONDONTWRITEBYTECODE=1 PYTHONSAFEPATH=1
export PYTHONPATH="$base/src${PYTHONPATH:+:$PYTHONPATH}"
umask 027

case "${1:-}" in
    check|run)
        if [ "$#" -eq 2 ]; then
            if [ "$1" = check ]; then
                exec python3 -s -m go2_runtime --check --config "$2"
            fi
            exec python3 -s -m go2_runtime --config "$2"
        fi
        ;;
    probe-camera)
        if [ "$#" -eq 2 ]; then
            exec python3 -s -m go2_runtime.probe_camera "$2"
        fi
        ;;
    ctl)
        shift
        exec python3 -s -m go2_runtime.cli "$@"
        ;;
esac
echo "Usage: $0 check BODY.json | probe-camera BODY.json | run BODY.json | ctl {status,place,unlock,arm,disarm} ..." >&2
exit 2
