Import("env")

from pathlib import Path
import subprocess


def merge_wokwi_bin(source, target, env, **kwargs):
    build_dir = Path(env.subst("$BUILD_DIR"))
    python_exe = env.subst("$PYTHONEXE")
    esptool_dir = Path(env.PioPlatform().get_package_dir("tool-esptoolpy"))
    esptool = esptool_dir / "esptool.py"
    merged_bin = build_dir / "merged.bin"

    cmd = [
        python_exe,
        str(esptool),
        "--chip",
        "esp32",
        "merge_bin",
        "-o",
        str(merged_bin),
        "0x1000",
        str(build_dir / "bootloader.bin"),
        "0x8000",
        str(build_dir / "partitions.bin"),
        "0x10000",
        str(build_dir / "firmware.bin"),
    ]

    print("Merging ESP32 image for Wokwi:", merged_bin)
    subprocess.run(cmd, check=True)


env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", merge_wokwi_bin)
