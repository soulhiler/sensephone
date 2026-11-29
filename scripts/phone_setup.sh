#!/data/data/com.termux/files/usr/bin/bash
# Scan3D: один раз подготовить телефон к расчёту модели.
# Запускать в Termux (версия с F-Droid или GitHub, не из Google Play).
# Ставит внутрь Termux отдельный Debian и в него COLMAP. Корень телефона не нужен,
# система телефона не меняется: всё живёт внутри Termux и удаляется вместе с ним.
set -e

echo "== 1/4 обновляю Termux"
pkg update -y
pkg install -y proot-distro curl

echo "== 2/4 доступ к памяти телефона (появится окно — разрешите)"
if [ ! -d "$HOME/storage/downloads" ]; then
  termux-setup-storage
  sleep 5
fi

echo "== 3/4 ставлю Debian внутрь Termux"
if [ ! -d "$PREFIX/var/lib/proot-distro/installed-rootfs/debian" ]; then
  proot-distro install debian
fi

echo "== 4/4 ставлю COLMAP в Debian (несколько сотен мегабайт)"
proot-distro login debian -- bash -c "apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y colmap && colmap -h | head -3"

curl -sL https://raw.githubusercontent.com/soulhiler/sensephone/main/scripts/phone_sfm.sh -o "$HOME/scan3d_sfm.sh"
chmod +x "$HOME/scan3d_sfm.sh"

echo
echo "Готово. Расчёт последней съёмки:  ~/scan3d_sfm.sh"
echo "Расчёт конкретной съёмки:         ~/scan3d_sfm.sh scan_20261129_210000"
