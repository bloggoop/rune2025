#!/bin/bash
PC=06

REMOTE_USER="pc${PC}"
REMOTE_HOST="192.168.2.1${PC}"
CURRENT_EPOCH=$(date +%s)

read -s -p "请输入 ${REMOTE_USER} 的密码: " PASSWORD
echo

# sshpass 自动应答 SSH 密码，然后远程 sudo -S 从管道读同一密码
sshpass -p "$PASSWORD" ssh "${REMOTE_USER}@${REMOTE_HOST}" \
    "echo '$PASSWORD' | sudo -S date -s @${CURRENT_EPOCH}"