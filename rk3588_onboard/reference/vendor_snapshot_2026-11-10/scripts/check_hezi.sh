#!/bin/bash

# 🔥 关键修改：只屏蔽SIGTERM和SIGHUP，不屏蔽SIGINT
# - SIGTERM：pkill默认发送的信号（我们屏蔽它，防止pkill误杀脚本�?# - SIGHUP：终端关闭时发送的信号（我们屏蔽它，防止关闭终端杀死脚本）
# - SIGINT：Ctrl+C发送的信号（我们不屏蔽，允许正常退出）
trap '' SIGTERM SIGHUP

# 无限循环监控
while true
do
    if ! pgrep -x "hezi" > /dev/null
    then
        echo "[$(date '+%Y-%m-%d %H:%M:%S')] hezi 进程不存在，正在启动..."
        
        # 临时恢复所有信号，让hezi可以正常被杀�?        trap - SIGTERM SIGHUP
        setsid ./hezi > ./hezi.log 2>&1 &
        # 立即重新保护脚本
        trap '' SIGTERM SIGHUP
    fi

    sleep 3
done
