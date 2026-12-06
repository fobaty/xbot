#!/bin/bash
# XBOT Wi-Fi and network manager.
#
# Wi-Fi is used in one of two exclusive modes. The manager first tries the saved
# uplinks, newest first and then any other saved network in range, and keeps the
# station link when one answers. When none answers it serves the access point on
# wlan0 instead. Both modes never run together: on the Zero 2 W radio an access
# point beside a station link drops every client, regardless of the encryption
# settings.
#
# NAT and forwarding for AP clients are applied explicitly: NetworkManager's
# shared mode is not enough when another firewall (Docker) owns the FORWARD
# policy.
#
# With --watch the manager leaves the radio alone and only samples the uplink.
# After FAILOVER_SECONDS without a usable link it starts the access point, so an
# uplink that disappears after boot does not strand the robot. The station is
# not retried while the hotspot serves clients: restarting xbot-wifi returns to
# station-first.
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
# The access point subnet must not collide with the uplink LAN. A previous
# default of 192.168.10.1 duplicated a common office router address, so clients
# joined to both networks sent every packet to the wrong gateway. The AP owns
# 192.168.11.0/24; nothing else may be served from that range.
GATEWAY="192.168.11.1"
# AP mode has no station to follow, so a fixed channel keeps the profile stable;
# 7 avoids the usual router channels 1 and 11.
CHAN="7"
# Watchdog tunables. The environment form exists for bench tests only; the unit
# runs the defaults.
WATCH_INTERVAL=${WATCH_INTERVAL:-10}
FAILOVER_SECONDS=${FAILOVER_SECONDS:-60}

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
    echo "WARN: invalid AP gateway '$GATEWAY', using default 192.168.11.1"
    GATEWAY="192.168.11.1"
fi

# 1.5 Cleanup: earlier versions served the access point on the virtual uap0
# interface. This manager never creates it, so rebind any client profile that
# was pinned to it and remove a leftover interface.
nmcli -t -f NAME,TYPE connection show 2>/dev/null | grep -i "wireless" | cut -d: -f1 | while read -r name; do
    mode=$(nmcli -g 802-11-wireless.mode connection show "$name" 2>/dev/null)
    iface=$(nmcli -g connection.interface-name connection show "$name" 2>/dev/null)
    if [ "$mode" = "infrastructure" ] && [ "$iface" = "uap0" ]; then
        echo "Rebinding client profile '$name' from uap0 to wlan0..."
        nmcli connection modify "$name" connection.interface-name wlan0 || echo "WARN: failed to rebind '$name'"
    fi
done
if ip link show uap0 >/dev/null 2>&1; then
    echo "Removing leftover uap0 interface."
    nmcli device disconnect uap0 >/dev/null 2>&1 || true
    ip link set uap0 down 2>/dev/null || true
    iw dev uap0 del 2>/dev/null || true
fi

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
    local log_file="/tmp/xbot_ap.log"
    : > "$log_file"
    nmcli connection add type wifi con-name "$SSID" ifname "$iface" ssid "$SSID" >> "$log_file" 2>&1
    # The hotspot is pinned to WPA2-PSK with CCMP only. Recent iOS and Android
    # clients refuse an access point whose beacon offers TKIP or pre-RSN
    # ciphers, and the firmware here mis-handles mixed offers.
    #
    # PMF is explicitly disabled with the symbolic value: the numeric enum is
    # not stable across NetworkManager versions ("disable" is 1 here, but 2 on
    # releases where the order differs). The brcmfmac firmware rejects the
    # group-key install when 802.11w is negotiated, and clients then associate
    # but receive no unicast traffic.
    # shellcheck disable=SC2086 # the key/value pair is intentionally split
    nmcli connection modify "$SSID" wifi.mode ap wifi.band bg wifi.channel "$CHAN" \
        wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PASS" \
        wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp \
        wifi-sec.pmf disable \
        ipv4.addresses "$GATEWAY/24" ipv4.method shared ipv6.method ignore \
        connection.autoconnect no >> "$log_file" 2>&1
    sleep 1
    if nmcli connection up "$SSID" >> "$log_file" 2>&1; then
        return 0
    fi
    # A failed activation leaves brcmfmac wedged in station mode: the firmware
    # refuses the switch back to AP mode until the radio is fully recycled. Drop
    # the profile, disconnect and power-cycle the radio.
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

# Serve the hotspot on wlan0 and open the path for its clients. Returns non-zero
# only when the access point itself refuses to activate.
serve_hotspot() {
    local ap_iface="wlan0" wan_iface
    nmcli -t -f NAME connection show | grep -Fx "${SSID}" | xargs -I{} nmcli connection delete "{}" >/dev/null 2>&1
    nmcli device disconnect "$ap_iface" >/dev/null 2>&1 || true
    if ! bring_up_ap "$ap_iface"; then
        return 1
    fi

    # Forced NAT for AP clients. Another firewall (Docker) can suppress the
    # MASQUERADE rule that NetworkManager 'shared' would add, so client internet
    # through the AP silently breaks. Ensure forwarding and add the rule for the
    # default-route (WAN) interface explicitly. Debian trixie ships nftables
    # without the iptables wrapper, so fall back to nft there.
    sudo sysctl -w net.ipv4.ip_forward=1 >/dev/null 2>&1
    wan_iface=$(ip route show default | awk '{print $5; exit}')
    if [ -n "$wan_iface" ] && [ "$wan_iface" != "$ap_iface" ]; then
        if command -v iptables >/dev/null 2>&1; then
            sudo iptables -t nat -C POSTROUTING -s "$GATEWAY/24" -o "$wan_iface" -j MASQUERADE 2>/dev/null || \
                sudo iptables -t nat -A POSTROUTING -s "$GATEWAY/24" -o "$wan_iface" -j MASQUERADE
        else
            sudo nft add table ip xbot_nat 2>/dev/null
            sudo nft flush chain ip xbot_nat postrouting 2>/dev/null
            sudo nft add chain ip xbot_nat postrouting '{ type nat hook postrouting priority 100; }' 2>/dev/null
            sudo nft add rule ip xbot_nat postrouting ip saddr "$GATEWAY/24" oifname "$wan_iface" masquerade 2>/dev/null
        fi
    fi

    # Allow FORWARD between the AP interface and the WAN interface. Docker sets
    # the FORWARD chain policy to DROP, silently killing client traffic from the
    # AP. Inject ACCEPT rules at the top of the built-in chains so DOCKER-USER
    # cannot shadow them. Without a WAN there is nothing to forward, so skip the
    # rules.
    if [ -z "$wan_iface" ] || [ "$wan_iface" = "$ap_iface" ]; then
        echo "No WAN interface behind the access point; forwarding rules skipped."
        return 0
    fi
    if command -v iptables >/dev/null 2>&1; then
        sudo iptables -I FORWARD 1 -i "$ap_iface" -o "$wan_iface" -j ACCEPT
        sudo iptables -I FORWARD 1 -i "$wan_iface" -o "$ap_iface" -m state --state RELATED,ESTABLISHED -j ACCEPT
    else
        sudo nft add chain ip xbot_nat forward '{ type filter hook forward priority 0; policy accept; }' 2>/dev/null
        sudo nft flush chain ip xbot_nat forward 2>/dev/null
        sudo nft add rule ip xbot_nat forward iifname "$ap_iface" oifname "$wan_iface" accept 2>/dev/null
        sudo nft add rule ip xbot_nat forward iifname "$wan_iface" oifname "$ap_iface" ct state established,related accept 2>/dev/null
    fi
    return 0
}

ap_active() {
    nmcli -t -f NAME,DEVICE connection show --active 2>/dev/null | grep -qxF "${SSID}:wlan0"
}

# Uptime in whole seconds. The Pi has no RTC, so the wall clock can jump when
# NTP settles; outage windows are measured against this monotonic clock instead.
now_mono() {
    cut -d' ' -f1 /proc/uptime | cut -d. -f1
}

# A usable uplink: the station profile is active on wlan0 with a default route
# and its gateway answers. Internet reachability is deliberately not required --
# the hotspot exists for the case where the router itself is gone. The gateway
# is probed directly because a station link can stay associated while nothing
# crosses the air any more.
uplink_ok() {
    local gateway
    ap_active && return 1
    wlan0_connected || return 1
    gateway=$(ip -4 route show default dev wlan0 |
        awk '{ for (i = 1; i <= NF; i++) if ($i == "via") { print $(i + 1); exit } }')
    [ -n "$gateway" ] || return 1
    ping -c 1 -W 2 "$gateway" >/dev/null 2>&1
}

watch_loop() {
    local first_failure="" now
    echo "Watching the uplink; the hotspot follows after ${FAILOVER_SECONDS}s without one."
    while :; do
        if ap_active; then
            first_failure=""
        elif uplink_ok; then
            if [ -n "$first_failure" ]; then
                echo "Uplink is reachable again; the hotspot stays off."
                first_failure=""
            fi
        else
            now=$(now_mono)
            [ -n "$first_failure" ] || first_failure=$now
            if [ $((now - first_failure)) -ge "$FAILOVER_SECONDS" ]; then
                echo "No uplink for ${FAILOVER_SECONDS}s; serving the hotspot."
                if serve_hotspot; then
                    echo "Hotspot is up; the station stays off until the unit restarts."
                else
                    echo "ERROR: hotspot activation failed; retrying in ${FAILOVER_SECONDS}s."
                fi
                # Wait a full window before the next attempt even after a
                # failure: activation on a wedged radio must not be retried in a
                # tight loop.
                first_failure=$(now_mono)
            fi
        fi
        sleep "$WATCH_INTERVAL"
    done
}

# 2. Watchdog mode never selects a network; the radio stays where it is.
if [ "$WATCH" = true ]; then
    watch_loop
    exit 0
fi

# 3. Pick the network to join.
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

# 4. Hotspot or uplink, never both. A reachable saved network is the uplink and
# no access point is served; otherwise the access point is the only network.
if [ "$FORCE_AP" = true ]; then
    echo "Forced AP: starting the hotspot regardless of saved networks."
    serve_hotspot || { echo "ERROR: AP activation failed on wlan0."; exit 1; }
elif [ "$CONNECTED" = true ]; then
    echo "Wi-Fi uplink is up; the access point stays off."
    exit 0
else
    echo "No saved Wi-Fi reachable; starting the hotspot on wlan0."
    serve_hotspot || { echo "ERROR: AP activation failed on wlan0."; exit 1; }
fi
