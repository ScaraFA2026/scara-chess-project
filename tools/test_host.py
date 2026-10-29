"""Build/run portable host, protocol and runtime-dispatch regressions.

Example: python tools/test_host.py --out /tmp/scara-host-tests
Windows without a system compiler: add --zig <path-to-zig.exe>.
This never opens a CAN interface and never flashes hardware.
"""
from __future__ import annotations
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--zig", type=Path)
    parser.add_argument("--cc", default="cc")
    parser.add_argument("--cxx", default="c++")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    out = args.out.resolve()
    if root == out or root in out.parents:
        parser.error("--out must be outside the repository")
    out.mkdir(parents=True, exist_ok=True)
    cc = [str(args.zig.resolve()), "cc"] if args.zig else [args.cc]
    cxx = [str(args.zig.resolve()), "c++"] if args.zig else [args.cxx]
    if not Path(cc[0]).is_file() and not shutil.which(cc[0]):
        parser.error("C compiler unavailable; use --zig or --cc/--cxx")
    suffix = ".exe" if os.name == "nt" else ""
    inc = "mcu_src/scara_chess_embedded/Core/Inc"
    source = "mcu_src/scara_chess_embedded/Core/Src/host_protocol.c"
    warning = ["-Wall", "-Wextra", "-Werror"]
    env = os.environ.copy(); env["PYTHONDONTWRITEBYTECODE"] = "1"
    log_path = out / "host-tests.log"

    def run(label, command):
        print(label, flush=True)
        with log_path.open("a", encoding="utf-8") as log:
            log.write(label + "\n" + repr(command) + "\n"); log.flush()
            done = subprocess.run(command, cwd=root, env=env, stdout=log, stderr=subprocess.STDOUT)
        if done.returncode:
            print(log_path.read_text(encoding="utf-8", errors="replace")[-5000:], file=sys.stderr)
            raise RuntimeError(f"{label} failed ({done.returncode}); see {log_path}")

    log_path.write_text("Software tests only; test adapters do not represent physical measurements.\n", encoding="utf-8")
    try:
        protocol = out / ("host_protocol_test" + suffix)
        run("Build protocol test", cc + ["-std=c11", *warning, "-I", inc,
             "tests/host_protocol_test.c", source, "-o", str(protocol)])
        run("Run protocol test", [str(protocol)])
        for arm_test, uart in ((1, 1), (1, 0), (0, 0)):
            serial = out / (f"host_uart_{arm_test}_{uart}_test" + suffix)
            run(f"Build UART ARM_TEST={arm_test} HOST_UART={uart}", cc + ["-std=c11", *warning,
                "-I", "tests/uart_stubs", "-I", inc, "-DAPP_DIAGNOSTIC=0", f"-DAPP_ARM_TEST={arm_test}",
                f"-DAPP_HOST_UART={uart}", "tests/test_host_uart.c",
                "mcu_src/scara_chess_embedded/Core/Src/host_uart.c", "-o", str(serial)])
            run(f"Run UART ARM_TEST={arm_test} HOST_UART={uart}", [str(serial)])
        for diag in (0, 1):
            runtime = out / (f"host_runtime_{diag}_test" + suffix)
            run(f"Build runtime APP_DIAGNOSTIC={diag}", cc + ["-std=c11", *warning,
                "-I", "tests/runtime_stubs", "-I", inc, "-I", "mcu_src/scara_chess_embedded/Drivers/moteus_stm32",
                "-I", "mcu_src/scara_chess_embedded/Drivers/tmc2240_stm32/Inc",
                f"-DAPP_DIAGNOSTIC={diag}", "tests/host_runtime_test.c", source,
                "mcu_src/scara_chess_embedded/Core/Src/app_game.c",
                "mcu_src/scara_chess_embedded/Core/Src/ui_inputs.c", "-o", str(runtime)])
            run(f"Run runtime APP_DIAGNOSTIC={diag}", [str(runtime)])
        cpp = ["-std=c++17", *warning, "-I", "src/core_cpp/include", "src/core_cpp/src/kinematics.cpp"]
        test = out / ("kinematics_test" + suffix)
        solver = out / ("scara_ik" + suffix)
        run("Build C++ kinematics test", cxx + cpp + ["src/core_cpp/tests/kinematics_test.cpp", "-o", str(test)])
        run("Run C++ kinematics test", [str(test)])
        run("Build C++ IK tool", cxx + cpp + ["src/core_cpp/src/ik_cli.cpp", "-o", str(solver)])
        env["SCARA_IK_EXE"] = str(solver)
        run("Run Python host and C++-to-wire tests", [sys.executable, "-m", "unittest", "discover",
            "-s", "tests", "-p", "host_tool_test.py", "-v"])
        run("Run Python session and recipe tests", [sys.executable, "-m", "unittest", "discover",
            "-s", "tests", "-p", "host_session_test.py", "-v"])
        run("Run Python serial and ARM-test console tests", [sys.executable, "-m", "unittest", "discover",
            "-s", "tests", "-p", "host_arm_test_test.py", "-v"])
        run("Run mjbots CAN-FD adapter tests", [sys.executable, "-m", "unittest", "discover",
            "-s", "tests", "-p", "test_fdcanusb_transport.py", "-v"])
    except (OSError, RuntimeError) as exc:
        print(str(exc), file=sys.stderr)
        return 1
    print(f"All host/protocol/runtime tests passed. Log: {log_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
