#!/usr/bin/env bash
set -euo pipefail

test_root="$(mktemp -d)"
trap 'rm -rf -- "${test_root}"' EXIT
fake_bin="${test_root}/bin"
mkdir -p "${fake_bin}"

printf '#!/usr/bin/env bash\nprintf "%%s\\n" "${FAKE_SERVICES:-}"\n' > "${fake_bin}/rosservice"
printf '#!/usr/bin/env bash\nif [[ "${1:-}" == "list" ]]; then printf "%%s\\n" "${FAKE_TOPICS:-}"; else printf "%%b\\n" "${FAKE_TOPIC_INFO:-}"; fi\n' > "${fake_bin}/rostopic"
printf '#!/usr/bin/env bash\nprintf "launched" > "${LAUNCH_MARKER}"\n' > "${fake_bin}/roslaunch"
chmod +x "${fake_bin}/rosservice" "${fake_bin}/rostopic" "${fake_bin}/roslaunch"

guard="${1:?guard path required}"
marker="${test_root}/launched"
if PATH="${fake_bin}:${PATH}" FAKE_SERVICES="/camera/get_color_exposure" \
   LAUNCH_MARKER="${marker}" "${guard}" >/dev/null 2>&1; then
  echo "guard accepted an occupied camera service" >&2
  exit 1
fi
test ! -e "${marker}"

PATH="${fake_bin}:${PATH}" FAKE_SERVICES="" \
  FAKE_TOPICS="/camera/color/image_rect_color" \
  FAKE_TOPIC_INFO="Type: sensor_msgs/Image\\n\\nPublishers: None\\n\\nSubscribers:\\n * /block_dataset_capture_node" \
  LAUNCH_MARKER="${marker}" "${guard}" >/dev/null
test -e "${marker}"
rm -f "${marker}"

if PATH="${fake_bin}:${PATH}" FAKE_SERVICES="" \
   FAKE_TOPICS="/camera/color/image_rect_color" \
   FAKE_TOPIC_INFO="Type: sensor_msgs/Image\\n\\nPublishers:\\n * /camera/camera" \
   LAUNCH_MARKER="${marker}" "${guard}" >/dev/null 2>&1; then
  echo "guard accepted a topic with a real publisher" >&2
  exit 1
fi
test ! -e "${marker}"

PATH="${fake_bin}:${PATH}" FAKE_SERVICES="" FAKE_TOPICS="" \
  LAUNCH_MARKER="${marker}" "${guard}" >/dev/null
test -e "${marker}"
