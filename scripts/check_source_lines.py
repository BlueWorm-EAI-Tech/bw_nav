"""检查 Git 已跟踪及未忽略的自有文件，含空行、注释和末尾无换行的行。"""
import os
from hashlib import sha256
from pathlib import Path
import subprocess

LIMIT = 2000

# 限定到第三方原文件和生成产物的具体版本，不按整个驱动、模型目录或扩展名豁免。
# 文件变动后重新检查。Windows 检出时的 CRLF 不影响来源核对。
MODEL = "src/description/bw_pro_description/models/mantis25_right_wrist_pitch_reversed_v5"
RAPIDJSON = "src/communication/livox_ros_driver2/3rdparty/rapidjson"
EXTERNAL_OR_GENERATED = {
    # Livox 随附的 RapidJSON 头文件。
    f"{RAPIDJSON}/document.h":
        "6afae6a8825b03b4c6baa42a513e5a5242ac96b4c95968c07ee8bda8163eb3ff",
    f"{RAPIDJSON}/reader.h":
        "291f6d315a3617c9bd83d8b2836f9dc1e45a2a9770dcb0745f9eaaa603b715a6",
    f"{RAPIDJSON}/schema.h":
        "473b44fcb9f88d2fa7439e1c9f86899deae44205323a7ba7709e6b4b513f01fa",
    # FAST-LIO 及 PGO 引入的第三方单头文件。
    "src/perception/FAST_LIO/include/IKFoM_toolkit/esekfom/esekfom.hpp":
        "b990411209fe06ae64112c8bc807b0c2a13922fc1460ec2745c6701cc9344e85",
    "src/perception/FAST_LIO/include/matplotlibcpp.h":
        "360d70cb9a7dd6cb981622871204c394b56f856ef42abd0e07a011a5e146f4d6",
    "src/perception/fastlio_lc_pgo/include/scancontext/nanoflann.hpp":
        "8f9c744ee5590c6bb72dc355b28eecb2d1be1e41b54886d517c79912ce0db826",
    # 模型导出的碰撞清单、冻结的基准模型和轴向变换产物，见模型 README 和 verify_model.py。
    f"{MODEL}/mantis25_light_description/collision_manifest.json":
        "6516a57689859e6dfd373e649df2381f4483420729c524b89b3f29ebd488d0c3",
    f"{MODEL}/baseline_v4.urdf":
        "93af40bbb720edacdb7da931b9f450c81c5eb510baf1225b61a27692dd82c685",
    f"{MODEL}/mantis25_light_description/urdf/Mantis2.5_light_collision.urdf":
        "a904714d4122f76e7d6be32958336dc1b0d4cac6b197ea42d897af3f0fcd5bcc",
    # go2_wide_map_global_init 离线探测各场景及变体的汇总结果。
    "src/perception/lidar_localization_ros2/experiments/go2_wide_map_global_init/results.json":
        "2fd31f4f511997b845fa4361d1a8f5fa5ebbdf5097da145d8cb0d05bd983787b",
}


def check(root):
    files = subprocess.check_output([
        "git", "-C", str(root), "ls-files", "-z", "--cached", "--others", "--exclude-standard"
    ])
    checked = exempt = failures = 0
    for raw_name in sorted(set(files.split(b"\0"))):
        name = os.fsdecode(raw_name)
        path = root / name
        if not name or path.is_symlink() or not path.is_file():
            continue
        with path.open("rb") as stream:
            head = stream.read(8192)
            if b"\0" in head:
                continue
            data = head + stream.read()
        if name in EXTERNAL_OR_GENERATED:
            digest = sha256(data.replace(b"\r\n", b"\n")).hexdigest()
            if digest == EXTERNAL_OR_GENERATED[name]:
                exempt += 1
                continue
        checked += 1
        lines = len(data.splitlines())
        if lines > LIMIT:
            print(f"{name}: {lines} lines > {LIMIT}")
            failures += 1
    print(f"Checked {checked} files; {exempt} verified external/generated; {failures} exceeded {LIMIT} lines.")
    return failures


if __name__ == "__main__":
    raise SystemExit(bool(check(Path(__file__).resolve().parents[1])))
