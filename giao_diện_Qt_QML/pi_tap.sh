#!/bin/sh
# tap.sh X Y : one finger tap at screen pixel (X,Y) of the 480x320 panel, written into the touch device
D=/dev/input/touch-lcd
CAL="161,3938,181,3909"; [ -r /opt/adas/touch_cal ] && CAL=$(cat /opt/adas/touch_cal)
OPT=inverty; [ -r /opt/adas/touch_opts ] && OPT=$(cat /opt/adas/touch_opts)
set -- $1 $2 $(echo $CAL | tr , ' ')
RX=$(( $3 + $1 * ($4 - $3) / 480 )); RY=$(( $5 + $2 * ($6 - $5) / 320 ))
case "$OPT" in *invertx*) RX=$(( $4 - $1 * ($4 - $3) / 480 ));; esac
case "$OPT" in *inverty*) RY=$(( $6 - $2 * ($6 - $5) / 320 ));; esac
TV='\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0'; [ "$(uname -m)" = aarch64 ] || TV='\0\0\0\0\0\0\0\0'
b(){ printf "\\$(printf %03o $1)"; }
le16(){ b $(($1 & 255)); b $(($1 >> 8 & 255)); }
ev(){ printf "$TV"; le16 $1; le16 $2; le16 $(($3 & 65535)); le16 $(($3 >> 16 & 65535)); }
put(){ dd if=/tmp/ev.bin of=$D bs=4096 2>/dev/null; }
{ ev 3 0 $RX; ev 3 1 $RY; ev 3 24 200; ev 1 330 1; ev 0 0 0; } > /tmp/ev.bin; put
usleep 60000; { ev 3 0 $((RX+2)); ev 3 1 $((RY+2)); ev 0 0 0; } > /tmp/ev.bin; put; usleep 120000
{ ev 3 24 0; ev 1 330 0; ev 0 0 0; } > /tmp/ev.bin; put
