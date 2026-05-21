#!/bin/bash
PC=06

if [ -z "$PC" ]; then
    echo "错误: PC 变量未设置" >&2
    exit 1
fi

rsync -azv \
    --exclude='build/' \
    --exclude='log/' \
    --exclude='install/' \
    --exclude='record*/' \
    ../AutoAim \
    "pc${PC}@192.168.2.1${PC}:/home/pc${PC}/workspace/"
