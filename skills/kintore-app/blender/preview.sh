#!/bin/zsh
# 確認用：各種目の「始め」と「いちばん動かしたところ」を小さく書き出して、一覧の絵にまとめる
# 使い方：./preview.sh [id …]
cd "$(dirname "$0")"
B="${BLENDER:-/Applications/Blender.app/Contents/MacOS/Blender}"  # 別の場所に入れたときは BLENDER=… で指定
OUT="${TMPDIR:-/tmp}/kintore-preview"
mkdir -p "$OUT"
ids=("$@")
if [ ${#ids[@]} -eq 0 ]; then
  ids=($("$B" -b --factory-startup --python-expr "import sys; sys.path.insert(0,'.'); from exercises import EXERCISES; print('IDS:'+' '.join(EXERCISES))" 2>/dev/null | grep '^IDS:' | sed 's/^IDS://'))
fi
for id in $ids; do
  rm -rf "$OUT/$id"
  if "$B" -b --factory-startup --python-exit-code 1 -P make.py -- "$id" "$OUT/$id" 60 300 0,30 > "$OUT/$id.log" 2>&1; then
    ffmpeg -v error -y -i "$OUT/$id/f000.png" -i "$OUT/$id/f030.png" -filter_complex "hstack,drawtext=text='$id':x=8:y=8:fontsize=20:fontcolor=white" "$OUT/$id.png"
    echo "OK $id"
  else
    echo "NG $id"; grep -E "Error|line [0-9]+" "$OUT/$id.log" | tail -3
  fi
done
