#!/bin/bash
# Wi-Fi for the live page out in the yard: turns the Pi's Wi-Fi power saving off, and shows the signal.
# Run it on the Pi, standing where you will watch from:   bash scripts/wifi_check.sh
#
# Power saving lets the Wi-Fi doze between packets. It saves a little power and makes the stream stutter,
# worst when the signal is weak. This turns it off now and for every later connection to this network.
set -e
con=$(nmcli -t -f NAME,DEVICE connection show --active | awk -F: '$2 == "wlan0" { print $1; exit }')
if [ -z "$con" ]; then
    echo "The Wi-Fi (wlan0) is not connected." >&2
    exit 1
fi
sudo iw dev wlan0 set power_save off            # now, without dropping the connection (or the remote shell)
sudo nmcli connection modify "$con" 802-11-wireless.powersave 2     # and from the next connection on
echo "Wi-Fi power saving is off for '$con'."
echo
echo "The line with * is the network in use. SIGNAL: above 60 is good, 40-60 stutters at times, below 40 freezes."
echo "CHAN above 14 is 5 GHz: quicker, but much worse through walls than 2.4 GHz (channels 1-13)."
nmcli -f IN-USE,SSID,CHAN,RATE,SIGNAL dev wifi list ifname wlan0 --rescan no | grep -E '^IN-USE|^\*'
