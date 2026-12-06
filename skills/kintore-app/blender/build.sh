#!/bin/zsh
# 使い方：./build.sh bench squat …（何も書かなければ全種目）
# Blender で1コマずつ書き出し → ../demo/<id>.mp4（くり返し再生用）と ../demo/<id>.jpg（一覧の写真）を作る
set -e
cd "$(dirname "$0")"
B="${BLENDER:-/Applications/Blender.app/Contents/MacOS/Blender}"  # 別の場所に入れたときは BLENDER=… で指定
TMP="${TMPDIR:-/tmp}/kintore-frames"
OUT="${OUT:-../app/demo}"  # 書き出す場所
FRAMES=60
RES=600
mkdir -p "$OUT"
ids=("$@")
if [ ${#ids[@]} -eq 0 ]; then
  ids=($("$B" -b --factory-startup --python-expr "import sys; sys.path.insert(0,'.'); from exercises import EXERCISES; print('IDS:'+' '.join(EXERCISES))" 2>/dev/null | grep '^IDS:' | sed 's/^IDS://'))
fi
for id in $ids; do
  rm -rf "$TMP/$id"
  "$B" -b --factory-startup --python-exit-code 1 -P make.py -- "$id" "$TMP/$id" $FRAMES $RES > "$TMP-$id.log" 2>&1 || { echo "失敗：$id（$TMP-$id.log）"; continue; }
  ffmpeg -v error -y -framerate 24 -i "$TMP/$id/f%03d.png" -c:v libx264 -pix_fmt yuv420p -crf 27 -preset slow -movflags +faststart "$OUT/$id.mp4"
  ffmpeg -v error -y -i "$TMP/$id/f$(printf %03d $((FRAMES / 2))).png" -vf scale=400:400 -q:v 4 "$OUT/$id.jpg"
  echo "できた：$id"
done
