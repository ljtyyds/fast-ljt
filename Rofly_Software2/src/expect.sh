#!/usr/bin/expect
set timeout 30
spawn bash /home/fast/Rofly_Software2/src/mavros.sh
expect "password"
send "fast\r"
interact
