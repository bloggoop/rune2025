#!/bin/bash
PC=01

if [ -z "$PC" ]; then
    echo "错误: PC 变量未设置" >&2
    exit 1
fi

rsync -azv \
    --exclude='build/' \
    --exclude='log/' \
    --exclude='install/' \
    --exclude='.git/' \
    --exclude='MvSdkLog/' \
    --exclude='*.sh' \
    --exclude='record*/' \
    --exclude='*.git' \
    "pc${PC}@192.168.2.1${PC}:/home/pc${PC}/workspace/AutoAim" \
    ..