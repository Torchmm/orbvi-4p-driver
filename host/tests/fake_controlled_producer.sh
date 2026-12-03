#!/bin/sh
# Private integration-test child for orbvi-usb-service. It never opens USB,
# cameras, IIO, GPIO, or a Unix socket; it only verifies the inherited fd and
# waits for the service's signal-driven STOP path.
set -eu
socket_fd=
while [ "$#" -gt 0 ]; do
  case "$1" in
    --socket-fd)
      socket_fd=$2
      shift 2
      ;;
    --external-trigger|--software-trigger)
      shift
      ;;
    *)
      if [ "$#" -ge 2 ] && [ "${2#--}" = "$2" ]; then shift 2; else shift; fi
      ;;
  esac
done
[ -n "$socket_fd" ]
[ -e "/proc/$$/fd/$socket_fd" ]
trap 'exit 0' INT TERM
echo "fake controlled Producer ready fd=$socket_fd"
while :; do sleep 1; done
