"""BR 台架检查。离线读取 Debug ELF 符号，经 CMSIS-DAP 采样，不复位、暂停或烧录。"""
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
IDS = (4, 6, 7, 5)
FIELDS = {
    "fifo": "hfdcan2.msgRam.RxFIFO0SA", "slots": "hfdcan2.Init.RxFifo0ElmtsNbr",
    "stride": "hfdcan2.Init.RxFifo0ElmtSize", "map4": "can2_motor_data.feedback_map[3]",
    "id4": "motor_3508.ID4.motor_id", "base4": "motor_3508.ID4.motor_type",
    "tick": "uwTick", "loop": "last_ms", "ready": "Chassis_Control_Update::manual_ready",
    "stage": "stage", "fault": "fault", "valid": "frame_valid", "frame": "frame_ms",
    "dma": "rc_rx_started", "pos": "rx_dma_position", "session": "session_id",
    **{k: "Elrs." + k for k in ("right_x", "left_y", "left_x", "D", "E")},
    **{f"{k}{i}": f"motor_3508.ID{i}.{k}" for i in IDS
       for k in ("first_receive", "last_rx_ms", "target_speed", "speed")},
}


def run(cmd):
    result = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            timeout=20, text=True)
    if result.returncode:
        if result.stdout.count("BR_SAMPLE\n") < 2:
            raise RuntimeError(result.stdout.strip())
        print("SWD 传输中断，仅分析已完成的采样。", file=sys.stderr)
    return result.stdout


def symbols(elf):
    # GDB 只打开本地文件，不连接目标机。
    gdb = shutil.which("arm-none-eabi-gdb")
    if not gdb:
        # 普通终端未必继承 CubeIDE 配置的工具链路径。
        tools = Path.home() / ".local/share/stm32cube/bundles/gnu-tools-for-stm32"
        gdb = next(iter(sorted(tools.glob("*/bin/arm-none-eabi-gdb"), reverse=True)), None)
    if not gdb:
        raise RuntimeError("找不到 arm-none-eabi-gdb，请在 STM32 工具链终端运行。")
    cmd = [str(gdb), "-nx", "-q", "-batch", str(elf)]
    for key, var in FIELDS.items():
        cmd += ["-ex", f'printf "BR {key} %u %u\\n", (unsigned)&{var}, sizeof({var})']
    text = run(cmd)
    layout = {key: (int(addr), int(size)) for key, addr, size in
              re.findall(r"^BR (\w+) (\d+) (\d+)", text, re.M)}
    if layout.keys() != FIELDS.keys() or any(
            not (0x20000000 <= a < 0x20020000 and n in (1, 2, 4)) for a, n in layout.values()):
        raise RuntimeError("未找到完整的 BR 调试符号，请指定与板上固件匹配的 Debug ELF。")
    return layout


def sample(layout):
    # 只建 MEM-AP。按地址合并相邻变量，缩短无线 SWD 多次读的时间差。
    blocks = []
    for addr, size in sorted(layout.values()):
        end = (addr + size + 3) & ~3
        if not blocks or addr - blocks[-1][1] > 32:
            blocks.append([addr & ~3, end])
        else:
            blocks[-1][1] = max(blocks[-1][1], end)
    openocd = shutil.which("openocd") or str(Path.home() / ".local/bin/openocd")
    cmd = [openocd, "-f", "interface/cmsis-dap.cfg", "-c",
           "transport select swd; swd newdap br cpu -expected-id 0x6ba02477; "
           "dap create br.dap -chain-position br.cpu; target create br.mem mem_ap -dap br.dap -ap-num 0; "
           "adapter speed 1000; gdb port disabled; telnet port disabled; tcl port disabled; init"]
    reads = "; ".join(f'echo "RAM {a} [br.mem read_memory {a} 32 {(b-a)//4}]"' for a, b in blocks)
    # H723 的 CAN2 RX FIFO0（fdcan.c 中 RAM 偏移 194 个字，无过滤表）。
    # 只采样消息 RAM，不读写 FIFO 确认寄存器。残留帧不能证明当前在线。
    fifo = 0x4000AC00 + 194 * 4
    reads += f'; catch {{echo "FIFO [br.mem read_memory {fifo} 32 32]"}}'
    out = run(cmd + ["-c", "for {set i 0} {$i < 4} {incr i} {echo BR_SAMPLE; " + reads +
                     "; sleep 200}; shutdown"])
    for chunk in out.split("BR_SAMPLE\n")[1:]:
        memory = {}
        for addr, words in re.findall(r"^RAM (\d+) (.+)$", chunk, re.M):
            for i, word in enumerate(words.split()):
                memory[int(addr) + 4*i] = int(word, 0) & 0xffffffff
        if not all(a & ~3 in memory for a, n in layout.values()):
            continue
        row = {}
        for key, (addr, size) in layout.items():
            value = memory[addr & ~3] >> (8 * (addr % 4))
            row[key] = int.from_bytes(value.to_bytes(4, "little")[:size], "little", signed=size == 2)
        row["can_ids"] = {}
        data = re.search(r"^FIFO (.+)$", chunk, re.M)
        if data and (row["fifo"], row["slots"], row["stride"]) == (fifo, 8, 4):
            words = [int(w, 0) for w in data[1].split()]
            for h, dlc, payload in zip(words[::4], words[1::4], words[2::4]):
                if not (h & 0x60000000) and ((dlc >> 16) & 15) == 8:
                    can_id = (h >> 18) & 0x7ff
                    angle = int.from_bytes(payload.to_bytes(4, "little")[:2], "big")
                    row["can_ids"].setdefault(can_id, []).append(angle)
        row["map_ok"] = row["map4"] == layout["base4"][0] and row["id4"] == 4
        yield row


def report(rows):
    if len(rows) < 2:
        raise RuntimeError("采样失败，请检查调试器连接。")
    for r in rows:
        print(f"CH1/3/4={r['right_x']}/{r['left_y']}/{r['left_x']}  D/E={r['D']}/{r['E']}  "
              f"手动解锁={r['ready']}  阶段={r['stage']} 故障={r['fault']}  "
              f"遥控帧时间={r['frame']}  四轮目标={[r[f'target_speed{i}'] for i in IDS]}  "
              f"实测={[r[f'speed{i}'] for i in IDS]}")
    def frozen(k):
        return len({r[k] for r in rows}) == 1

    r = rows[-1]
    if frozen("tick") or frozen("loop"):
        print("系统时基或底盘任务没有推进，先确认程序在运行且 ELF 匹配。")
        return
    if not r["valid"] or frozen("frame"):
        print(f"未持续收到有效遥控帧，请查 UART7 和接收机。DMA启动={r['dma']} 位置={r['pos']}")
    elif not frozen("session"):
        print("遥控链路出现重连，恢复后需重新回中。")
    missing = [i for i in IDS if not r[f"first_receive{i}"] or frozen(f"last_rx_ms{i}")]
    if missing:
        print("CAN2 反馈未更新，检查电调 ID", missing)
        for i in missing:
            if not r[f"first_receive{i}"]:
                print(f"ID{i} 自本次初始化起未收到有效反馈")
            else:
                age = (r["tick"] - r[f"last_rx_ms{i}"]) & 0xffffffff
                print(f"ID{i} 曾收到反馈，最后一帧距采样约 {age} ms")
    seen = set().union(*(x["can_ids"] for x in rows))
    print("ID4 接收映射正常" if r["map_ok"] else "ID4 映射异常，请核实 ELF 和接收映射")
    print("CAN2 接收缓冲区采样（仅供核对，不代表在线）", [hex(i) for i in sorted(seen)])
    for can_id in sorted(seen):
        if 0x201 <= can_id <= 0x208:
            samples = [v for row in rows for v in row["can_ids"].get(can_id, [])]
            print(f"ID{can_id-0x200} 编码器采样 {samples}，以多次一致的值为准")
    if r["valid"] and not frozen("frame") and not r["ready"]:
        if r["D"] != -100 or r["E"] != -100:
            print("主控收到的 D/E 未同时达到 -100。")
        if any(r[k] for k in ("right_x", "left_y", "left_x")):
            print("主控未检测到三轴同时回中。")
    if r["fault"] or r["stage"] not in (0, 9, 16):
        print("爬升或故障占用底盘，检查阶段和故障码。")


if __name__ == "__main__":
    elf = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "build/Debug/BR.elf"
    print("请确保板上固件对应", elf, "，采样时保持摇杆回中。", flush=True)
    try:
        report(list(sample(symbols(elf))))
    except (OSError, RuntimeError, subprocess.TimeoutExpired, ValueError) as error:
        sys.exit(str(error))
