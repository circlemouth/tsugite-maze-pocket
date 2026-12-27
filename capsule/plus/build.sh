#!/bin/bash
set -eu
cd "$(dirname "$0")"
mkdir -p stl
python3 gears.py
printf '%s\n' split tall end start relay cap lid button high pin handle slide rock p12 p24 p12b p30b p17 p30 full once twice orbitbase axis ring core planet carrier right driver cross higher index | xargs -P 4 -I@ openscad -D 'part="@"' -o stl/@.stl plus.scad
