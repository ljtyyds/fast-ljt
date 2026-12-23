#!/usr/bin/env bash
set -e
source /opt/ros/noetic/setup.bash
export BAG="${1:-$HOME/rofly-bag-1.bag}"
export OUT="$(mktemp -d /tmp/rofly-demo.XXXXXX)"
echo "$OUT"
ls -lh "$BAG"
test -d "$OUT" && test -n "$OUT" || exit 1
rosbag info "$BAG" | grep -E 'messages:|/Odometry |/cloud_registered '
python3 - <<'PY'
import os, rosbag, math
with rosbag.Bag(os.environ["BAG"]) as b:
    for topic in ["/Odometry", "/Odometry_imu"]:
        rows = []
        for _, m, t in b.read_messages(topics=[topic]):
            p = m.pose.pose.position
            rows.append(math.hypot(p.x, p.y, p.z))
            if len(rows) == 20:
                break
        print(topic, m.header.frame_id, len(rows), round(max(rows), 4))
PY
python3 - <<'PY'
import os, rosbag
from pathlib import Path
with rosbag.Bag(os.environ["BAG"]) as b:
    for name in ["forward", "down"]:
        topic = "/" + name + "/usb_cam/image_raw/compressed"
        _, m, t = next(b.read_messages(topics=[topic]))
        ext = ".png" if "png" in m.format.lower() else ".jpg"
        path = Path(os.environ["OUT"]) / (name + ext)
        print(path, path.write_bytes(m.data), "bytes")
PY
python3 - <<'PY'
import os, rosbag, math
from pathlib import Path
from sensor_msgs import point_cloud2 as pc
with rosbag.Bag(os.environ["BAG"]) as b:
    _, m, t = next(b.read_messages(topics=["/cloud_registered"]))
    pts = [p for p in pc.read_points(m, ("x","y","z"), skip_nans=True)
           if all(map(math.isfinite, p))]
    path = Path(os.environ["OUT"]) / "first.pcd"
    n = len(pts)
    with path.open("w") as f:
        print("VERSION .7\nFIELDS x y z\nSIZE 4 4 4", file=f)
        print("TYPE F F F\nCOUNT 1 1 1\nWIDTH", n, file=f)
        print("HEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0", file=f)
        print("POINTS", n, file=f)
        print("DATA ascii", file=f)
        for p in pts:
            print(*p, file=f)
    print(m.header.frame_id, n, path)
PY
file "$OUT"/*
head -n 10 "$OUT/first.pcd"
wc -l "$OUT/first.pcd"

