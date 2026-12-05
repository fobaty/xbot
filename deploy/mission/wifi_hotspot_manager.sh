#!/bin/bash
# XBOT Wi-Fi and network manager.
#
# Port of the LogicGate manager as it runs on the reference unit: the access
# point is served on the virtual uap0 interface while wlan0 stays connected to
# the router, and the AP falls back to wlan0 only when the radio cannot hold
# both. The virtual-interface attempt is the capability test, because the SDIO
# ID of the Zero 2 W is shared with older single-vif chips.
#
# NAT and forwarding for AP clients are applied explicitly: NetworkManager's
# shared mode is not enough when another firewall (Docker) owns the FORWARD
# policy.
#
# Usage: wifi_hotspot_manager.sh [--force] [--force-ap] [SSID]

# 1. Argument processing
FORCE_RECONNECT=false
FORCE_AP=false
DEVICE_ID=$(cat /sys/class/net/wlan0/address 2>/dev/null | tr -d ':\n' | tail -c 4 | tr '[:lower:]' '[:upper:]')
[ -z "$DEVICE_ID" ] && DEVICE_ID="UNIT"
SSID="XBOT_${DEVICE_ID}" # Unique AP name derived from device ID

for arg in "$@"; do
    if [ "$arg" == "--force" ]; then
        FORCE_RECONNECT=true
    elif [ "$arg" == "--force-ap" ]; then
        FORCE_AP=true
    elif [ -n "$arg" ]; then
        # Backward-compatible positional argument: explicit SSID name
        SSID=$arg
    fi
done

STORED_FILE="/opt/xbot/.system_wifi_conn"
PASS="xBot54321"
GATEWAY="192.168.10.1"

# Optional per-unit override written by the installer or by hand.
AP_SETTINGS_FILE="/etc/xbot/network.conf"
if [ -f "$AP_SETTINGS_FILE" ]; then
    # shellcheck disable=SC1090
    . "$AP_SETTINGS_FILE"
fi
if ! [[ "$GATEWAY" =~ ^([0-9]{1,3})\.([0-9]{1,3})\.([0-9]{1,3})\.([0-9]{1,3})$ ]] \
    || [ "${BASH_REMATCH[1]}" -gt 255 ] \
    || [ "${BASH_REMATCH[2]}" -gt 255 ] \
    || [ "${BASH_REMATCH[3]}" -gt 255 ] \
    || [ "${BASH_REMATCH[4]}" -gt 255 ]; then
    echo "WARN: invalid AP gateway '$GATEWAY', using default 192.168.10.1"
    GATEWAY="192.168.10.1"
fi

# 1.5 Self-heal: uap0 is a virtual AP-only interface. Any *client*
# (infrastructure) connection bound to it must be rebound to wlan0,
# otherwise NetworkManager tries to associate uap0 with the saved
# client network and the AP activation fails (802.1X timeout).
nmcli -t -f NAME,TYPE connection show 2>/dev/null | grep -i "wireless" | cut -d: -f1 | while read -r name; do
    mode=$(nmcli -g 802-11-wireless.mode connection show "$name" 2>/dev/null)
    iface=$(nmcli -g connection.interface-name connection show "$name" 2>/dev/null)
    if [ "$mode" = "infrastructure" ] && [ "$iface" = "uap0" ]; then
        echo "Rebinding client profile '$name' from uap0 to wlan0..."
        nmcli connection modify "$name" connection.interface-name wlan0 || echo "WARN: failed to rebind '$name'"
    fi
done

wlan0_connected() {
    local state ip
    state=$(nmcli -t -g GENERAL.STATE device show wlan0 2>/dev/null)
    ip=$(nmcli -t -g IP4.ADDRESS device show wlan0 2>/dev/null)
    [ -n "$state" ] && [ -n "$ip" ] && echo "$state" | grep -qi connected
}

# Saved wireless profiles sorted by most recent connection first, never our own
# AP profile.
saved_profiles() {
    nmcli -t -f NAME,TYPE,TIMESTAMP connection show | sort -t: -k3 -nr | grep "802-11-wireless" | grep -v "^${SSID}:" | cut -d: -f1
}

bring_up_ap() {
    local iface="$1"
    local may_recycle="${2:-true}"
    local log_file="/tmp/xbot_ap.log"
    local pmf_arg=""
    : > "$log_file"
    nmcli connection add type wifi con-name "$SSID" ifname "$iface" ssid "$SSID" >> "$log_file" 2>&1
    # pmf 1 (optional 802.11w) is only needed for APs hosted directly on wlan0
    # of single-vif brcmfmac radios, whose firmware rejects the GTK install when
    # PMF is negotiated. uap0 never needs it. The sysfs SDIO ID alone cannot tell
    # a Zero 2 W (dual-vif capable BCM43436) from a Pi 3B / Zero W, so the actual
    # interface is the decision factor here, not the chip model.
    if [ "$iface" = "wlan0" ]; then
        pmf_arg="wifi-sec.pmf 1"
    fi
    # shellcheck disable=SC2086 # $pmf_arg is an intentionally split key/value pair
    nmcli connection modify "$SSID" wifi.mode ap wifi.band bg wifi.channel "$CHAN" \
        wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PASS" $pmf_arg \
        wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp \
        ipv4.addresses "$GATEWAY/24" ipv4.method shared ipv6.method ignore \
        connection.autoconnect no >> "$log_file" 2>&1
    sleep 1
    if nmcli connection up "$SSID" >> "$log_file" 2>&1; then
        return 0
    fi
    if [ "$may_recycle" != true ]; then
        # Probing path (client already connected): never power-cycle the radio,
        # that would drop the live client link. A uap0 activation failure here
        # just means the radio is single-vif; leave the client untouched.
        echo "WARN: AP activation failed on $iface (probe, client link preserved)."
        return 1
    fi
    # A failed station attempt leaves brcmfmac single-vif radios wedged: the
    # firmware refuses the switch back to AP mode until the radio is fully
    # recycled. Drop the profile, disconnect and power-cycle the radio.
    echo "WARN: AP activation failed, recycling radio and retrying (see $log_file)."
    nmcli connection down "$SSID" >/dev/null 2>&1
    nmcli device disconnect "$iface" >/dev/null 2>&1
    nmcli radio wifi off >/dev/null 2>&1
    sleep 2
    nmcli radio wifi on >/dev/null 2>&1
    sleep 3
    nmcli connection up "$SSID" >> "$log_file" 2>&1
    return $?
}

try_uap0_ap() {
    if ip link show uap0 > /dev/null 2>&1; then
        sudo ip link set uap0 down
        sudo iw dev uap0 del
        sleep 1
    fi
    sleep 1
    if sudo iw dev wlan0 interface add uap0 type __ap 2>/tmp/xbot_uap0.err; then
        sudo ip link set uap0 up
        sleep 2
        bring_up_ap uap0 "${1:-true}"
    else
        echo "WARN: uap0 unavailable: $(cat /tmp/xbot_uap0.err)"
        false
    fi
}

drop_uap0() {
    nmcli connection delete "$SSID" >/dev/null 2>&1
    if ip link show uap0 > /dev/null 2>&1; then
        sudo ip link set uap0 down
        sudo iw dev uap0 del
    fi
}

# 2. Pick the network to join.
CONNECTED=false
TARGET=$(saved_profiles | head -n 1)

if [ "$FORCE_RECONNECT" = true ]; then
    nmcli connection down id "$(nmcli -t -f NAME,DEVICE connection show --active | grep ':wlan0$' | cut -d: -f1)" >/dev/null 2>&1 || true
fi

if [ -n "$TARGET" ]; then
    echo "Trying last connected network: $TARGET"
    if nmcli -w 20 connection up "$TARGET" ifname wlan0 >/dev/null 2>&1; then
        echo "Connected to $TARGET."
        echo "$TARGET" > "$STORED_FILE"
        CONNECTED=true
    fi
fi

if [ "$CONNECTED" != true ]; then
    # Tier 2: the last network is gone, so look for any other saved network
    # that is currently in range.
    nmcli device wifi rescan ifname wlan0 >/dev/null 2>&1
    sleep 3
    AVAILABLE=$(nmcli -g SSID device wifi list 2>/dev/null | sed '/^$/d' | sort -u)
    # shellcheck disable=SC2044 # profile names never contain whitespace
    for name in $(saved_profiles); do
        [ "$name" = "$TARGET" ] && continue
        ssid=$(nmcli -g 802-11-wireless.ssid connection show "$name" 2>/dev/null)
        if [ -n "$AVAILABLE" ] && [ -n "$ssid" ] && grep -qxF "$ssid" <<< "$AVAILABLE"; then
            echo "Trying available saved network: $name"
            if nmcli -w 20 connection up "$name" ifname wlan0 >/dev/null 2>&1; then
                echo "Connected to $name."
                echo "$name" > "$STORED_FILE"
                CONNECTED=true
                break
            fi
        fi
    done
fi
wlan0_connected && CONNECTED=true

# 3. Determine channel (critical for uap0 stability: the AP must sit on the
# channel the station is tuned to).
sleep 2
CHAN=$(nmcli -f IN-USE,CHAN device wifi | grep -F '*' | awk '{print $2}' | head -n 1)
[ -z "$CHAN" ] && CHAN="7"

# 4. Hotspot. Dual-vif radios (Pi 4/5, Zero 2 W) can serve the AP on a virtual
# uap0 interface while wlan0 stays connected as a client. Single-vif radios
# (BCM43430/43438 on Pi 3B / Zero W) cannot run both modes at once; there the AP
# is only brought up on wlan0 when no client link is available.
nmcli -t -f NAME connection show | grep -Fx "${SSID}" | xargs -I{} nmcli connection delete "{}" >/dev/null 2>&1

if [ "$FORCE_AP" = true ]; then
    echo "Forced AP: starting hotspot regardless of saved networks."
    if try_uap0_ap; then
        AP_IFACE="uap0"
    else
        drop_uap0
        if ! bring_up_ap wlan0; then
            echo "ERROR: AP activation failed on wlan0."
            exit 1
        fi
        AP_IFACE="wlan0"
    fi
elif [ "$CONNECTED" = true ]; then
    # Try the virtual uap0 interface first: dual-vif radios (Pi Zero 2 W, Pi 4/5)
    # can serve the AP alongside a live client link. The uap0 probe fails on true
    # single-vif chips (BCM43438 on Pi 3B / Zero W), which is the reliable test -
    # their SDIO ID (02D0:A9A6) is shared with the newer chip, so a sysfs-based
    # check alone misclassifies the Zero 2 W. The probe runs with the radio
    # recycle disabled so a failed probe never drops the client link.
    if try_uap0_ap false; then
        AP_IFACE="uap0"
        echo "Hotspot $SSID active on uap0 alongside the client link."
    else
        drop_uap0
        echo "Radio cannot serve the hotspot alongside the client link; keeping the client, no hotspot."
        exit 0
    fi
else
    if try_uap0_ap; then
        AP_IFACE="uap0"
        echo "Hotspot $SSID active on uap0."
    else
        drop_uap0
        AP_IFACE="wlan0"
        echo "No saved Wi-Fi in range; starting hotspot on wlan0."
        if ! bring_up_ap "$AP_IFACE"; then
            drop_uap0
            echo "ERROR: AP activation failed on wlan0."
            exit 1
        fi
    fi
fi

# 7. Forced NAT for AP clients. Another firewall (Docker) can suppress the
# MASQUERADE rule that NetworkManager 'shared' would add, so client internet
# through the AP silently breaks. Ensure forwarding and add the rule for the
# default-route (WAN) interface explicitly. Debian trixie ships nftables
# without the iptables wrapper, so fall back to nft there.
sudo sysctl -w net.ipv4.ip_forward=1 >/dev/null 2>&1
WAN_IFACE=$(ip route show default | awk '{print $5; exit}')
if [ -n "$WAN_IFACE" ] && [ "$WAN_IFACE" != "$AP_IFACE" ]; then
    if command -v iptables >/dev/null 2>&1; then
        sudo iptables -t nat -C POSTROUTING -s "$GATEWAY/24" -o "$WAN_IFACE" -j MASQUERADE 2>/dev/null || \
            sudo iptables -t nat -A POSTROUTING -s "$GATEWAY/24" -o "$WAN_IFACE" -j MASQUERADE
    else
        sudo nft add table ip xbot_nat 2>/dev/null
        sudo nft flush chain ip xbot_nat postrouting 2>/dev/null
        sudo nft add chain ip xbot_nat postrouting '{ type nat hook postrouting priority 100; }' 2>/dev/null
        sudo nft add rule ip xbot_nat postrouting ip saddr "$GATEWAY/24" oifname "$WAN_IFACE" masquerade 2>/dev/null
    fi
fi

# 8. Allow FORWARD between the AP interface and the WAN interface. Docker sets
# the FORWARD chain policy to DROP, silently killing client traffic from the AP.
# Inject ACCEPT rules at the top of the built-in chains so DOCKER-USER cannot
# shadow them.
if command -v iptables >/dev/null 2>&1; then
    sudo iptables -I FORWARD 1 -i "$AP_IFACE" -o "$WAN_IFACE" -j ACCEPT
    sudo iptables -I FORWARD 1 -i "$WAN_IFACE" -o "$AP_IFACE" -m state --state RELATED,ESTABLISHED -j ACCEPT
else
    sudo nft add chain ip xbot_nat forward '{ type filter hook forward priority 0; policy accept; }' 2>/dev/null
    sudo nft flush chain ip xbot_nat forward 2>/dev/null
    sudo nft add rule ip xbot_nat forward iifname "$AP_IFACE" oifname "$WAN_IFACE" accept 2>/dev/null
    sudo nft add rule ip xbot_nat forward iifname "$WAN_IFACE" oifname "$AP_IFACE" ct state established,related accept 2>/dev/null
fi
