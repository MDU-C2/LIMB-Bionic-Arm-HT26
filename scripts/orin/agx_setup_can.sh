#! /bin/sh
# Jonas Gerne, Majd
# Setting up CAN for the Jetson AGX Orin following NVIDIA's developer guide:
# https://docs.nvidia.com/jetson/archives/r36.4.3/DeveloperGuide/HR/ControllerAreaNetworkCan.html
# (2025-09-19)

set -eu

script_name="$0"

usage() {
  echo "This script configures the CAN interfaces on the Jetson AGX Orin."
  echo ""
  echo "Usage: $script_name [can0 [reload]|loopback|--help|-h]"
  echo "  can0     Configure only CAN0 in normal mode for a two-node test."
  echo "  reload   Bring CAN0 and CAN1 down, reload mttcan, then configure CAN0."
  echo ""
  echo "  loopback"
  echo "    If loopback is specified, the virtual interface will be set up as a loopback"
  echo "    interface, allowing you to receive the messages you send on the same"
  echo "    interface. This way you can easily check if the CAN controller is set up"
  echo "    correctly."
  echo ""
  echo "  -h, --help"
  echo "    Display this help message."
}

arg="${1:-}"

reload="${2:-}"
if [ "$arg" = "--help" ] || [ "$arg" = "-h" ]; then
  usage
  exit 0
fi

if [ "$#" -gt 2 ] || { [ "$#" -eq 2 ] && { [ "$arg" != can0 ] || [ "$reload" != reload ]; }; }; then
  usage >&2
  exit 2
fi

case "$arg" in
  can0) interfaces=can0 ;;
  ''|loopback) interfaces='can0 can1' ;;
  *) usage >&2; exit 2 ;;
esac

if [ "$(id -u)" -ne 0 ]; then
  echo "FATAL: This script must be run as root so it can set up the CAN interface." >&2
  exit 1
fi

if [ "$(tr -d '\000' < /proc/device-tree/model)" != "Jetson AGX Orin Developer Kit" ]; then
  echo "FATAL: This pin configuration requires a Jetson AGX Orin Developer Kit." >&2
  exit 1
fi

command -v busybox >/dev/null || { echo "FATAL: BusyBox is required." >&2; exit 1; }

check_controller() {
  status_path="/proc/device-tree/mttcan@$1/status"
  if [ ! -r "$status_path" ] || [ "$(tr -d '\000' < "$status_path")" != "okay" ]; then
    echo "FATAL: CAN controller at $1 is disabled or missing in the device tree." >&2
    exit 1
  fi
}

check_controller c310000
if [ "$arg" != can0 ]; then
  check_controller c320000
fi

# Log each setup command in the caller's terminal, including Activity over SSH.
set -x
modprobe can
modprobe can_raw
if [ "$reload" = reload ]; then
  ip link set can0 down
  if ip link show dev can1 >/dev/null 2>&1; then
    ip link set can1 down
  fi
  modprobe -r mttcan
fi
modprobe mttcan

for interface in $interfaces; do
  ip link set "$interface" down
done

# Configure the AGX Orin J30 pins using the NVIDIA pinmux table.
busybox devmem 0x0c303018 w 0xc458  # CAN0 DIN
busybox devmem 0x0c303010 w 0xc400  # CAN0 DOUT
if [ "$arg" != can0 ]; then
  busybox devmem 0x0c303008 w 0xc458  # CAN1 DIN
  busybox devmem 0x0c303000 w 0xc400  # CAN1 DOUT
fi

echo "Configuring Jetson AGX Orin CAN interfaces..." >&2

for interface in $interfaces; do
  if [ "$arg" = loopback ]; then
    ip link set "$interface" type can bitrate 500000 loopback on listen-only off
  else
    ip link set "$interface" type can bitrate 1000000 \
      loopback off listen-only off berr-reporting on restart-ms 100
  fi
  ip link set "$interface" up
done
set +x
echo "CAN interface configured. Checking controller state."

#if [ "$arg" = "loopback" ]; then
#  # This will set up a loopback on the CAN interface so we can receive what we send on the same interface.
#  ip link set can0 up type can bitrate 500000 loopback on
#  ip link set can1 up type can bitrate 500000 loopback on
#  echo "Loopback activated" >&2
#else
#  # TODO: Figure out the properties we want the CAN interface to have.
#  ip link set can0 up type can bitrate 1000000 berr-reporting on restart-ms 100
#  ip link set can1 up type can bitrate 1000000 berr-reporting on restart-ms 100
#fi
