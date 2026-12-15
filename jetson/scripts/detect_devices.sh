#!/bin/bash
# Lists every USB serial port and joystick with the IDs udev sees.
#   ./scripts/detect_devices.sh            just show them
#   sudo ./scripts/detect_devices.sh --write   ask which one is which and write exact rules
#                                              (/etc/udev/rules.d/98-rover-local.rules, by serial number)
set -euo pipefail
attr() { udevadm info -q property -n "$1" | sed -n "s/^$2=//p"; }
devs=()
for d in /dev/ttyACM* /dev/ttyUSB* /dev/input/js*; do
  [ -e "$d" ] || continue
  devs+=("$d")
  printf '%-16s vendor=%s product=%s serial=%s  %s\n' "$d" "$(attr "$d" ID_VENDOR_ID)" "$(attr "$d" ID_MODEL_ID)" \
    "$(attr "$d" ID_SERIAL_SHORT)" "$(attr "$d" ID_MODEL)"
done
[ ${#devs[@]} -gt 0 ] || { echo "No serial ports or joysticks found. Plug the CAN adapter and the ESP32 in."; exit 1; }
[ "${1:-}" = "--write" ] || { echo; echo "Run with --write (as root) to create exact rules."; exit 0; }
[ "$(id -u)" = 0 ] || { echo "--write needs sudo"; exit 1; }

rule() {  # $1 device  $2 symlink  $3 extra
  local v p s; v=$(attr "$1" ID_VENDOR_ID); p=$(attr "$1" ID_MODEL_ID); s=$(attr "$1" ID_SERIAL_SHORT)
  local sub=tty; [[ "$1" == /dev/input/* ]] && sub=input
  local m="SUBSYSTEM==\"$sub\", ATTRS{idVendor}==\"$v\", ATTRS{idProduct}==\"$p\""
  [ -n "$s" ] && m="$m, ATTRS{serial}==\"$s\""
  [ "$sub" = input ] && m="$m, KERNEL==\"js[0-9]*\""
  echo "$m, SYMLINK+=\"$2\", MODE=\"0666\", ENV{ID_MM_DEVICE_IGNORE}=\"1\"$3"
}
pick() {
  local i=1; for d in "${devs[@]}"; do echo "  $i) $d  $(attr "$d" ID_MODEL)"; i=$((i+1)); done
  read -rp "$1 (number, empty = skip): " n; [ -n "$n" ] && echo "${devs[$((n-1))]}" >&3 || true
}
OUT=/etc/udev/rules.d/98-rover-local.rules
[ -f $OUT ] && cp $OUT $OUT.bak.$(date +%Y%m%d%H%M%S)
echo "# written by detect_devices.sh $(date)" > $OUT
can=$(pick "Which one is the CAN adapter?" 3>&1 1>/dev/tty)
[ -n "$can" ] && rule "$can" rover_can ', TAG+="systemd", ENV{SYSTEMD_WANTS}+="rover-can.service"' >> $OUT
esp=$(pick "Which one is the ESP32?" 3>&1 1>/dev/tty)
[ -n "$esp" ] && rule "$esp" rover_esp32 "" >> $OUT
joy=$(pick "Which one is the joystick (only if on the Jetson)?" 3>&1 1>/dev/tty)
[ -n "$joy" ] && rule "$joy" rover_joy "" >> $OUT
echo "---- $OUT"; cat $OUT
udevadm control --reload-rules && udevadm trigger --subsystem-match=tty --subsystem-match=input
sleep 2; ls -l /dev/rover_* 2>/dev/null || true
echo "Note: two identical chips WITHOUT serial numbers cannot be told apart by udev; then plug them into fixed USB ports."
