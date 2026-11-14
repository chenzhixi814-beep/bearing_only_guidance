#!/bin/sh

# ========== 固定配置（绝对不动）==========
MONITOR_PART="/userdata"
CCD_DIR="/userdata/record/ccd"
IR_DIR="/userdata/record/ir"
VL_DIR="/userdata/record/vl"
MIN_FREE=30        # 低于此值开始删除
TARGET_FREE=40     # 高于此值停止删除（缓冲）
CHECK_INTERVAL=10

# 检查并创建 CCD_DIR
if [ ! -d "$CCD_DIR" ]; then
    mkdir -p "$CCD_DIR"
    echo "Created directory: $CCD_DIR"
else
    echo "Directory exists: $CCD_DIR (skipping)"
fi

# 检查并创建 IR_DIR
if [ ! -d "$IR_DIR" ]; then
    mkdir -p "$IR_DIR"
    echo "Created directory: $IR_DIR"
else
    echo "Directory exists: $IR_DIR (skipping)"
fi

# 检查并创建 IR_DIR
if [ ! -d "$VL_DIR" ]; then
    mkdir -p "$VL_DIR"
    echo "Created directory: $VL_DIR"
else
    echo "Directory exists: $VL_DIR (skipping)"
fi

# ========== 【稳定获取磁盘空间】Buildroot专用 ==========
get_free_percent() {
    local info=$(df -k "$MONITOR_PART" 2>/dev/null | tail -n1)
    local total=$(echo "$info" | awk '{print $2}')
    local free=$(echo "$info" | awk '{print $4}')

    if [ -z "$total" ] || [ "$total" -eq 0 ]; then
        echo 100
        return
    fi

    echo $(( free * 100 / total ))
}

# ========== 提取组序号（适配 ccd_00000_00015.mkv / ir_00000_00015.mkv）==========
get_groups() {
    ls "$1"/"$2"*_*.mkv 2>/dev/null | sed -E 's/.*\/'"$2"'([0-9]+)_.*/\1/' | grep -E '^[0-9]+$' | sort -n | uniq
}

# ========== 合并两组组号并排序，取最老的 ==========
get_all_groups_sorted() {
    local ccd_groups=$(get_groups "$CCD_DIR" "ccd_")
    local ir_groups=$(get_groups "$IR_DIR" "ir_")
    # 合并去重排序
    echo "$ccd_groups $ir_groups" | tr ' ' '\n' | grep -E '^[0-9]+$' | sort -n | uniq
}

# ========== 按组号同步删除 ccd 和 ir ==========
delete_group() {
    local group="$1"
    echo "  -> 删除组 $group（ccd + ir 同步）"
    rm -f "$CCD_DIR/ccd_${group}"_*.mkv 2>/dev/null
    rm -f "$IR_DIR/ir_${group}"_*.mkv 2>/dev/null
}

# ========== 主循环 ==========
echo "===== 磁盘清理守护（Buildroot专用）====="

while true; do
    echo -e "\n========================================"
    echo "检查时间: $(date 2>/dev/null)"
    echo "========================================"

    free=$(get_free_percent)
    echo "$MONITOR_PART 剩余空间: $free%"

    if [ "$free" -lt "$MIN_FREE" ]; then
        echo "空间不足 ${MIN_FREE}%，开始清理（目标: ${TARGET_FREE}%）..."

        # 持续删除直到空间达到 TARGET_FREE
        while true; do
            free=$(get_free_percent)
            echo "  当前剩余: $free%"

            if [ "$free" -ge "$TARGET_FREE" ]; then
                echo "  已达到目标空间 ${TARGET_FREE}%，停止清理"
                break
            fi

            # 获取所有组号（合并 ccd + ir），取最老的
            all_groups=$(get_all_groups_sorted)
            if [ -z "$all_groups" ]; then
                echo "  无可删除文件，停止清理"
                break
            fi

            oldest=$(echo "$all_groups" | head -n1)
            delete_group "$oldest"

            # 每删一组后短暂等待，让系统刷新磁盘状态
            sleep 1
        done
    else
        echo "空间充足（>= ${MIN_FREE}%），无需清理"
    fi

    sleep $CHECK_INTERVAL
done