#!/usr/bin/env bash
# Сохранить сборку в постоянный выпуск своей версии: v<версия> / scan3d-<версия>-<коммит>.apk.
# Ничего не удаляет и не перезаписывает: если такой файл уже есть — пропускает.
# Аргументы: путь к APK, полный хэш коммита.
set -euo pipefail
apk="$1"
sha="$2"
short="${sha:0:7}"
ver=$(git show "$sha:app/build.gradle.kts" | grep -oP 'versionName = "\K[^"]+')
tag="v$ver"
name="scan3d-$ver-$short.apk"
if ! gh release view "$tag" >/dev/null 2>&1; then
  notes=$(awk -v v="## $ver " 'index($0, v) == 1 {on = 1; next} /^## / {on = 0} on' CHANGELOG.md 2>/dev/null || true)
  [ -n "$notes" ] || notes="Scan3D $ver"
  # метка — на текущий коммит (служебному ключу GitHub нельзя ставить метки на старые коммиты);
  # коммит, из которого собран APK, — в имени файла
  notes="$notes

Коммит сборки — 7 знаков в имени файла."
  gh release create "$tag" --target "$(git rev-parse HEAD)" --title "Scan3D $ver" --notes "$notes" --latest=false || gh release view "$tag" >/dev/null
fi
if gh release view "$tag" --json assets -q '.assets[].name' | grep -qx "$name"; then
  echo "уже сохранено: $tag/$name"
else
  cp "$apk" "$name"
  gh release upload "$tag" "$name"
  echo "сохранено: $tag/$name"
fi
