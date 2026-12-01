#!/bin/sh
# README 4절을 한 번에: OpenCR 고정 이름 /dev/kitoru_opencr + dialout 권한. 사용(젯슨): sudo sh ~/kitoru/robot/tools/jetson/setup_opencr.sh
set -e
[ "$(id -u)" = 0 ] || { echo "sudo 로 실행하세요"; exit 1; }
U=${SUDO_USER:-rotic}
cat > /etc/udev/rules.d/99-kitoru-opencr.rules <<'R'
SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5740", SYMLINK+="kitoru_opencr", GROUP="dialout", MODE="0660", ENV{ID_MM_DEVICE_IGNORE}="1"
R
usermod -aG dialout "$U"
udevadm control --reload-rules
udevadm trigger --subsystem-match=tty
sleep 2
ls -l /dev/kitoru_opencr && echo "끝: $U 를 dialout 에 넣음 (새 로그인부터 적용)"
