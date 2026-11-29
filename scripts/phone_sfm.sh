#!/data/data/com.termux/files/usr/bin/bash
# Scan3D, шаг 1 расчёта на телефоне: где стояла камера при каждом снимке + редкое облако точек.
# Считает COLMAP на процессоре телефона (видеокарта NVIDIA не нужна).
# Вход:  Загрузки/Scan3D/scan_.../  (снимки и frames.csv из приложения Scan3D)
# Выход: Загрузки/Scan3D/scan_.../colmap/  (положения камер, облако точек points.ply, журнал)
set -e

SRC_ROOT="$HOME/storage/downloads/Scan3D"
SCAN="${1:-$(ls -1t "$SRC_ROOT" 2>/dev/null | grep '^scan_' | head -1)}"
SRC="$SRC_ROOT/$SCAN"
if [ -z "$SCAN" ] || [ ! -d "$SRC" ]; then
  echo "Не нашёл съёмку в $SRC_ROOT"
  exit 1
fi

ROOTFS="$PREFIX/var/lib/proot-distro/installed-rootfs/debian"
IN="/root/scan3d/$SCAN"   # путь внутри Debian
WORK="$ROOTFS$IN"
rm -rf "$WORK"
mkdir -p "$WORK/images" "$WORK/sparse"

# Берём только резкие снимки: столбец blur_px в frames.csv посчитан по гироскопу во время съёмки.
kept=0; dropped=0
if [ -f "$SRC/frames.csv" ]; then
  while IFS=, read -r idx file t exp iso focus dac skew rate blur rest; do
    [ "$idx" = "idx" ] && continue
    [ -f "$SRC/$file" ] || continue
    if awk -v b="$blur" 'BEGIN{exit !(b+0 <= 2.0)}'; then
      cp "$SRC/$file" "$WORK/images/"; kept=$((kept+1))
    else
      dropped=$((dropped+1))
    fi
  done < "$SRC/frames.csv"
else
  cp "$SRC"/img_*.jpg "$WORK/images/"; kept=$(ls "$WORK/images" | wc -l)
fi
echo "Съёмка $SCAN: беру $kept резких снимков, отбрасываю $dropped смазанных"
if [ "$kept" -lt 3 ]; then echo "Слишком мало снимков"; exit 1; fi

# Номинальная калибровка из приложения: fx fy cx cy в строке "1 PINHOLE ..."
read -r FX FY CX CY < <(awk '$1=="1" && $2=="PINHOLE" {print $5, $6, $7, $8}' "$SRC/cameras.txt" 2>/dev/null || true)
FX=${FX:-3356.56}; CX=${CX:-2312}; CY=${CY:-1736}
echo "Начальная калибровка: f=$FX cx=$CX cy=$CY (COLMAP её уточнит)"

termux-wake-lock 2>/dev/null || true
START=$(date +%s)
proot-distro login debian -- bash -c "
set -e
export QT_QPA_PLATFORM=offscreen
cd '$IN'
step() { echo; echo \"== \$1  (\$(date +%H:%M:%S))\"; }
step '1/4 ищу особые точки на снимках'
colmap feature_extractor --database_path db.db --image_path images \
  --ImageReader.single_camera 1 --ImageReader.camera_model SIMPLE_RADIAL \
  --ImageReader.camera_params '$FX,$CX,$CY,0' \
  --SiftExtraction.use_gpu 0 --SiftExtraction.max_image_size 1600
step '2/4 сопоставляю соседние снимки'
colmap sequential_matcher --database_path db.db --SiftMatching.use_gpu 0 \
  --SequentialMatching.overlap 12 --SequentialMatching.quadratic_overlap 1
step '3/4 восстанавливаю положения камеры и точки'
colmap mapper --database_path db.db --image_path images --output_path sparse
step '4/4 итог'
colmap model_analyzer --path sparse/0
colmap model_converter --input_path sparse/0 --output_path sparse/0/points.ply --output_type PLY
" 2>&1 | tee "$WORK/log.txt"
END=$(date +%s)
termux-wake-unlock 2>/dev/null || true

mkdir -p "$SRC/colmap"
cp -r "$WORK/sparse" "$SRC/colmap/" 2>/dev/null || true
cp "$WORK/log.txt" "$SRC/colmap/log.txt"
echo
echo "Время расчёта: $(( (END-START)/60 )) мин $(( (END-START)%60 )) с"
echo "Результат: Загрузки/Scan3D/$SCAN/colmap/  (облако точек: sparse/0/points.ply)"
