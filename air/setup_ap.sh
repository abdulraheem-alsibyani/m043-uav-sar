#!/bin/bash
# Turns the RTL8812AU (wlan1) into the drone's Wi-Fi access point.
# The Pi becomes 10.42.0.1 and hands out addresses to the ground station.
# Usage: sudo ./setup_ap.sh "your-wifi-password"
PSK=${1:?usage: sudo ./setup_ap.sh "your-wifi-password"}
nmcli con delete droneap 2>/dev/null
nmcli con add type wifi ifname wlan1 con-name droneap autoconnect yes ssid M043-UAV \
  mode ap 802-11-wireless.band a 802-11-wireless.channel 36 \
  ipv4.method shared ipv4.addresses 10.42.0.1/24 \
  wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PSK" \
  802-11-wireless.powersave 2
cp "$(dirname "$0")/ground-station.conf" /etc/NetworkManager/dnsmasq-shared.d/
nmcli con up droneap
