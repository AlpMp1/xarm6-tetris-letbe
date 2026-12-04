#!/usr/bin/env bash
set -euo pipefail

camera_service="/camera/get_color_exposure"
raw_topic="/camera/color/image_raw"
rect_topic="/camera/color/image_rect_color"

if rosservice list 2>/dev/null | grep -Fxq "${camera_service}"; then
  echo "[block-dataset] 检测到已有相机服务 ${camera_service}，为避免抢占设备，采集工具拒绝启动。" >&2
  exit 41
fi

topics="$(rostopic list 2>/dev/null || true)"
topic_has_publishers() {
  local topic="$1"
  grep -Fxq "${topic}" <<<"${topics}" || return 1
  rostopic info "${topic}" 2>/dev/null | awk '
    /^Publishers:/ { in_publishers = 1; next }
    /^Subscribers:/ { in_publishers = 0 }
    in_publishers && /^ \*/ { found = 1 }
    END { exit(found ? 0 : 1) }
  '
}

if topic_has_publishers "${raw_topic}" || topic_has_publishers "${rect_topic}"; then
  echo "[block-dataset] 检测到已有 /camera 彩色图像发布者，为避免与正式流程冲突，采集工具拒绝启动。" >&2
  exit 42
fi

echo "[block-dataset] /camera 未被占用，正在启动 Gemini 335 与 image_proc。"
exec roslaunch letbe block_dataset_camera_stack.launch
