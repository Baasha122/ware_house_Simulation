#!/usr/bin/env bash
set -e
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GZ_SIM_RESOURCE_PATH="${DIR}/models:${GZ_SIM_RESOURCE_PATH}"
[ -f /opt/ros/jazzy/setup.bash ] && source /opt/ros/jazzy/setup.bash || true
chmod +x "${DIR}/scripts/warehouse_mission_bridge.py" "${DIR}/ros2_ws/src/warehouse_agv_pkg/warehouse_agv_pkg/warehouse_mission_node.py" 2>/dev/null || true

BRIDGE_PID=""
HTTP_PID=""
cleanup() {
  [ -n "$BRIDGE_PID" ] && kill "$BRIDGE_PID" 2>/dev/null || true
  [ -n "$HTTP_PID" ] && kill "$HTTP_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# 1. Start Smart Warehouse Mission Bridge (http://localhost:8770)
echo "Starting Smart Warehouse Bridge on http://localhost:8770 ..."
python3 "${DIR}/scripts/warehouse_mission_bridge.py" &
BRIDGE_PID=$!

# 2. Serve dashboard.html on http://localhost:8095
if ! (echo > /dev/tcp/127.0.0.1/8095) >/dev/null 2>&1; then
  echo "Starting Warehouse Dashboard on http://localhost:8095 ..."
  python3 -m http.server 8095 --directory "${DIR}" >/dev/null 2>&1 &
  HTTP_PID=$!
  sleep 1
fi

URL="http://localhost:8095/dashboard.html"
echo "Opening Dashboard: ${URL}"
if command -v explorer.exe >/dev/null 2>&1; then
  explorer.exe "${URL}" >/dev/null 2>&1 || true
elif command -v xdg-open >/dev/null 2>&1; then
  xdg-open "${URL}" >/dev/null 2>&1 || true
fi

# 3. Launch Enclosed 30x20x8m Smart Warehouse World in Gazebo Harmonic
echo "Launching Smart Warehouse Digital Twin (Gazebo Harmonic)..."
gz sim -r "${DIR}/worlds/smart_warehouse.sdf"
