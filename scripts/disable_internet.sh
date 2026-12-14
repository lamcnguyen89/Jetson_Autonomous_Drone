#!/usr/bin/env bash
# Disable all Wi-Fi radios for connectivity tests.

disable_internet() {
    local failed=0
    echo "Disabling all Wi-Fi radios (this disconnects Wi-Fi sessions)..."
    # Try both controls even if one fails. 'wifi' leaves Bluetooth/WWAN alone.
    if ! nmcli radio wifi off; then
        echo "Could not disable Wi-Fi in NetworkManager." >&2
        failed=1
    fi
    if ! rfkill block wifi; then
        echo "Could not block Wi-Fi radios with rfkill." >&2
        failed=1
    fi
    (( failed == 0 )) || return 1
    echo "Wi-Fi radios are software-blocked. Ethernet is unchanged."
}

main() {
    set -euo pipefail
    (( EUID == 0 )) || { echo "Run this script with sudo." >&2; exit 1; }
    local command
    for command in nmcli rfkill; do
        command -v "$command" >/dev/null || {
            echo "Required command is missing: $command" >&2
            exit 1
        }
    done
    disable_internet
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    main "$@"
fi
