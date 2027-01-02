#!/bin/bash
# The live page at every power-on, beside the follow program. Run it on the Pi, at home on the Wi-Fi:
#   bash scripts/live_page.sh on [settings file]      (default config/pi5_backyard_follow.yaml)
#   bash scripts/live_page.sh off
# The follow program shows up on it when it is started with --share. Only the network the Pi is on now can open it.
set -e
cd "$(dirname "$0")/.."
unit=/etc/systemd/system/follow-page.service
if [ "$1" = off ]; then
    sudo systemctl disable --now follow-page.service
    echo "The live page is off, now and at power-on."
    exit 0
fi
[ "$1" = on ] || { sed -n 2,5p "$0"; exit 2; }
config=$(realpath "${2:-config/pi5_backyard_follow.yaml}")
[ -f "$config" ] || { echo "No such file: $config" >&2; exit 1; }
home=$(ip -4 -o route show dev wlan0 scope link | awk '$1 ~ /\// { print $1; exit }')
[ -n "$home" ] || { echo "The Wi-Fi (wlan0) is not connected, so the home network is not known." >&2; exit 1; }

# Left alone, the Pi stops looking for the Wi-Fi for minutes after four failed tries. Now it never gives up.
con=$(nmcli -t -f NAME,DEVICE connection show --active | awk -F: '$2 == "wlan0" { print $1; exit }')
[ -z "$con" ] || sudo nmcli connection modify "$con" connection.autoconnect yes connection.autoconnect-retries 0

# Everything here makes the page give way: it only gets processor time nobody else wants, and when memory runs
# out it goes first. Before= makes its folder exist when follow starts; follow starts just the same if the page fails.
sudo tee "$unit" > /dev/null <<UNIT
[Unit]
Description=Live camera page
Before=follow-auto.service
StartLimitIntervalSec=0

[Service]
User=$USER
WorkingDirectory=$PWD
ExecStart=/usr/bin/python3 -m followdrone.page --config "$config" --allow $home
RuntimeDirectory=followdrone
RuntimeDirectoryMode=0700
RuntimeDirectoryPreserve=yes
Restart=always
RestartSec=5
TimeoutStopSec=5
Nice=19
CPUSchedulingPolicy=idle
CPUWeight=idle
IOSchedulingClass=idle
OOMScoreAdjust=1000
MemoryMax=400M
Environment=OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1

[Install]
WantedBy=multi-user.target
UNIT
sudo systemctl daemon-reload
sudo systemctl enable follow-page.service
sudo systemctl restart follow-page.service
for _ in 1 2 3 4 5 6 7 8 9 10; do [ -s ~/.followdrone-code ] && break; sleep 1; done      # the page makes it
echo "The live page is on, now and at every power-on, for $home only: http://$(hostname).local:8080"
echo "Everybody on that network can watch. To correct it from a phone or laptop, enter this code there once: $(cat ~/.followdrone-code)"
