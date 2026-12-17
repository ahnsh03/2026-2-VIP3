#!/usr/bin/env bash
set -euo pipefail

container="${VIP3_CONTAINER_NAME:-vip3-parking-ros}"
reference="${VIP3_PARKING_REFERENCE:-$HOME/ERP42_MORAI_vision_v4}/src/erp42_parking_prototype/src/erp42_parking"
if [[ ! -f "$reference/vision_detector.py" || ! -f "$reference/planner.py" ]]; then
    echo "ERP42 reference missing. Set VIP3_PARKING_REFERENCE to the ERP42_MORAI_vision_v4 folder." >&2
    exit 1
fi

runtime="$(docker exec "$container" mktemp -d /tmp/vip3-parking-reference.XXXXXXXX)"
trap 'docker exec "$container" rm -rf -- "$runtime"' EXIT
docker cp "$reference" "$container:$runtime/"
docker exec -it "$container" bash -lc '
    reference_dir="$1"
    shift
    source /root/ws/devel/setup.bash
    export PYTHONPATH="$reference_dir${PYTHONPATH:+:$PYTHONPATH}"
    export QT_X11_NO_MITSHM=1
    exec python3 /root/ws/src/vip3_parking/scripts/reverse_parking.py "$@"
' bash "$runtime" "$@"
