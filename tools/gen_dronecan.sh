#!/bin/sh
# Regenerate app/dronecan/dronecan.[ch], the application's DroneCAN types, transport and node
# services, with sfwa-dronecan (https://github.com/sfwa/dronecan).
#
#   tools/gen_dronecan.sh [SFWA_DRONECAN_DIR] [UPSTREAM_DSDL_DIR]
#
# Defaults: ../dronecan next to this repository, and the standard DSDL its conformance run
# fetched (python3 conformance/run.py there). The thiemar types come from dsdl/thiemar.
set -eu
here=$(cd "$(dirname "$0")/.." && pwd)
dc=${1:-$here/../dronecan}
dsdl=${2:-$dc/conformance/build/upstream/DSDL}
[ -d "$dsdl/uavcan" ] || { echo "no DSDL at $dsdl (run python3 conformance/run.py in sfwa-dronecan)" >&2; exit 1; }

# Both directions of every type: the firmware links only the functions it calls (the node
# decodes requests and encodes responses), and the host tests use the rest to play the other
# nodes on the bus.
PYTHONPATH="$dc/python" python3 -m sfwa_dronecan generate -o "$here/app/dronecan" \
    --frame classic --no-reflective --services node,allocation \
    -t uavcan.equipment.esc.RawCommand=both \
    -t uavcan.equipment.indication.BeepCommand=both \
    -t uavcan.equipment.esc.Status=both \
    -t thiemar.equipment.esc.Status=both \
    -t uavcan.protocol.param.GetSet=both \
    -t uavcan.protocol.param.ExecuteOpcode=both \
    -t uavcan.protocol.file.BeginFirmwareUpdate=both \
    -t uavcan.protocol.RestartNode=both \
    -t uavcan.protocol.enumeration.Begin=both \
    -t uavcan.protocol.enumeration.Indication=both \
    -t uavcan.protocol.GetNodeInfo=both \
    -t uavcan.protocol.NodeStatus=both \
    "$dsdl/uavcan" "$here/dsdl/thiemar"
