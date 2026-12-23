sudo ip route del default via 192.168.144.1 dev eth0
sudo nmcli con down robot && sudo nmcli con up robot
