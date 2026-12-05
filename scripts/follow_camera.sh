#!/bin/bash
SCRIPTS="$(cd "$(dirname "$0")" && pwd)"
source "$SCRIPTS/setup_env.sh"
until gz service -l 2>/dev/null | grep -q "/gui/follow"; do sleep 2; done
sleep 10
gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 10000 \
    --req 'x: 1.8, y: 1.8, z: 2.0'
gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 10000 \
    --req 'data: "iris"'
