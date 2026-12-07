#!/bin/bash
# XBOT Wi-Fi manager: joins a saved uplink and serves the access point.
#
# The radio is used in one of three layouts:
#   - uplink only on single-vif radios (Pi 3B, Pi Zero W);
#   - uplink on wlan0 plus AP on uap0 on dual-vif radios (Zero 2 W, Pi 4/5);
#   - AP only when no saved network answers, on uap0 or wlan0.
#
# With --watch the manager leaves the radio alone and only samples the uplink.
# After 60 s without a usable uplink it starts the hotspot once; an active AP is
# never torn down, because rerunning the manager resets uap0 and drops clients.
#
# Usage: wifi_hotspot_manager.sh [--force] [--force-ap] [--watch] [SSID]

# 1. Argument processing
FORCE_RECONNECT=false
FORCE_AP=false
WATCH=false
DEVICE_ID=$(cat /sys/class/net/wlan0/address 2>/dev/null | tr -d ':\n' | tail -c 4 | tr '[:lower:]' '[:upper:]')
[ -z "$DEVICE_ID" ] && DEVICE_ID="UNIT"
SSID="XBOT_${DEVICE_ID}" # Unique AP name derived from device ID

for arg in "$@"; do
    if [ "$arg" == "--force" ]; then
        FORCE_RECONNECT=true
    elif [ "$arg" == "--force-ap" ]; then
        FORCE_AP=true
    elif [ "$arg" == "--watch" ]; then
        WATCH=true
    elif [ -n "$arg" ]; then
        # Backward-compatible positional argument: explicit SSID name
        SSID=$arg
    fi
done

STORED_FILE="/opt/xbot/.system_wifi_conn"
PASS="xBot54321"
GATEWAY="192.168.11.1"

# Optional per-unit override: the AP subnet gateway.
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
    echo "WARN: invalid AP gateway '$GATEWAY', using default 192.168.11.1"
    GATEWAY="192.168.11.1"
fi

# 1.5 Self-heal: uap0 is a virtual AP-only interface. Any client
# connection bound to it must be rebound to wlan0.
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

wlan0_gateway() {
    ip route show default dev wlan0 2>/dev/null | awk '{print $3; exit}'
}

# A station link is only usable when the gateway answers. A profile that is
# still "activated" after the router disappears would otherwise keep an old
# lease and hide the outage from the failover loop.
wlan0_usable() {
    wlan0_connected || return 1
    local gateway
    gateway=$(wlan0_gateway)
    [ -n "$gateway" ] || return 1
    command -v ping >/dev/null 2>&1 || return 0
    ping -c 1 -W 2 "$gateway" >/dev/null 2>&1
}

# The AP profile is named after the SSID and only ever bound to uap0 or wlan0.
ap_active() {
    local active
    active=$(nmcli -t -f NAME,DEVICE connection show --active 2>/dev/null)
    grep -Fxq "${SSID}:uap0" <<< "$active" || grep -Fxq "${SSID}:wlan0" <<< "$active"
}

# Saved wireless profiles sorted by most recent connection first, never our own AP profile.
saved_profiles() {
    nmcli -t -f NAME,TYPE,TIMESTAMP connection show | sort -t: -k3 -nr | grep "802-11-wireless" | grep -v "^${SSID}:" | cut -d: -f1
}

bring_up_ap() {
    local iface="$1"
    local may_recycle="${2:-true}"
    local log_file="/tmp/xbot_ap.log"
    : > "$log_file"
    nmcli connection add type wifi con-name "$SSID" ifname "$iface" ssid "$SSID" >> "$log_file" 2>&1
    # brcmfmac advertises WPA2/WPA3 transition mode and a TKIP group cipher by
    # default, and clients reject that mix (no station ever completes the
    # 4-way handshake). Pin the profile to WPA2-PSK with CCMP only and disable
    # PMF, which the firmware also mishandles when it negotiates 802.11w.
    nmcli connection modify "$SSID" wifi.mode ap wifi.band "$BAND" wifi.channel "$CHAN" \
        wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PASS" \
        wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp wifi-sec.pmf 1 \
        ipv4.addresses "$GATEWAY/24" ipv4.method shared ipv6.method ignore \
        connection.autoconnect no >> "$log_file" 2>&1
    sleep 1
    if nmcli connection up "$SSID" >> "$log_file" 2>&1; then
        return 0
    fi
    if [ "$may_recycle" != true ]; then
        echo "WARN: AP activation failed on $iface (probe, client link preserved)."
        return 1
    fi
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

# Long-running failover loop used by xbot-wifi-watchdog.service. Rerunning the
# whole manager on every tick deletes and recreates uap0, which resets the AP
# and changes its BSSID, so clients can never finish associating. The loop only
# starts a hotspot when the uplink has been unusable for 60 s and no AP is
# already serving.
watch_loop() {
    local misses=0
    echo "Watching the wlan0 uplink every 10 s."
    while true; do
        if wlan0_usable; then
            misses=0
        elif ap_active; then
            # Clients are already served by an AP; leave that link alone.
            misses=0
        else
            misses=$((misses + 1))
            echo "Uplink unusable for $((misses * 10)) s and no AP is active."
            if [ "$misses" -ge 6 ]; then
                echo "Starting the hotspot after 60 s without an uplink."
                "$0" || echo "WARN: hotspot activation failed; retrying in 60 s."
                misses=0
            fi
        fi
        sleep 10
    done
}

if [ "$WATCH" = true ]; then
    watch_loop
    exit 0
fi

# 2. Pick the network to join.
CONNECTED=false
TARGET=$(saved_profiles | head -n 1)
if [ -n "$TARGET" ]; then
    echo "Trying last connected network: $TARGET"
    # --force drops the existing profile first, so a stuck association or a
    # stale lease cannot keep the old link alive.
    if [ "$FORCE_RECONNECT" = true ]; then
        nmcli connection down "$TARGET" >/dev/null 2>&1
    fi
    if nmcli -w 20 connection up "$TARGET" ifname wlan0 >/dev/null 2>&1; then
        echo "Connected to $TARGET."
        echo "$TARGET" > "$STORED_FILE"
        CONNECTED=true
    fi
fi

if [ "$CONNECTED" != true ]; then
    nmcli device wifi rescan ifname wlan0 >/dev/null 2>&1
    sleep 3
    AVAILABLE=$(nmcli -g SSID device wifi list 2>/dev/null | sed '/^$/d' | sort -u)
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

# 3. Determine channel
# The Zero 2 W has a single wiphy, so the access point has to beacon on the
# station's channel; an AP on another channel is visible but clients cannot
# associate. Read the live wlan0 channel: the scan cache can list several BSSIDs
# of the same SSID with different channels, and only one of them is in use.
station_channel() {
    local chan
    chan=$(sudo iw dev wlan0 info 2>/dev/null | sed -n 's/^[[:space:]]*channel \([0-9][0-9]*\).*/\1/p' | head -n 1)
    if [ -z "$chan" ]; then
        chan=$(nmcli -t -f IN-USE,CHAN device wifi list 2>/dev/null | awk -F: '$1 == "*" { print $2; exit }')
    fi
    echo "$chan"
}

sleep 2
CHAN=$(station_channel)
BAND="bg"
if [ -z "$CHAN" ]; then
    CHAN="7"
elif [ "$CHAN" -gt 14 ] 2>/dev/null; then
    BAND="a"
fi

# 4. Hotspot (Concurrent uap0 + wlan0)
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

# 5. Forced NAT for AP clients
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

# 6. Allow FORWARD between AP and WAN interfaces
if command -v iptables >/dev/null 2>&1; then
    sudo iptables -I FORWARD 1 -i "$AP_IFACE" -o "$WAN_IFACE" -j ACCEPT
    sudo iptables -I FORWARD 1 -i "$WAN_IFACE" -o "$AP_IFACE" -m state --state RELATED,ESTABLISHED -j ACCEPT
else
    sudo nft add chain ip xbot_nat forward '{ type filter hook forward priority 0; policy accept; }' 2>/dev/null
    sudo nft flush chain ip xbot_nat forward 2>/dev/null
    sudo nft add rule ip xbot_nat forward iifname "$AP_IFACE" oifname "$WAN_IFACE" accept 2>/dev/null
    sudo nft add rule ip xbot_nat forward iifname "$WAN_IFACE" oifname "$AP_IFACE" ct state established,related accept 2>/dev/null
fi
