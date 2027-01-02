#!/usr/bin/env python3
"""조장이 죽어도 떼가 하던 것을 이어 가는지, 진짜 프로그램 셋 (조장 둘 · 드론 48 대의 시뮬레이터) 으로 잰다. run-failover.sh 가 부른다"""
import csv
import json
import math
import pathlib
import shutil
import signal
import subprocess
import sys
import tempfile
import time

HERE = pathlib.Path(__file__).resolve().parents[1]
OUT = HERE / "artifacts" / "failover"
OUT.mkdir(parents=True, exist_ok=True)
REPORT = OUT / "report.csv"
running = []


def start(name, *command):
    log = open(OUT / f"{name}.log", "a")
    process = subprocess.Popen([str(c) for c in command], stdout=log, stderr=subprocess.STDOUT)
    running.append(process)
    return process


# 켜 둔 떼 (포트 9001 · 9002) 를 건드리지 않게: 열쇠와 설정을 옮겨 포트만 바꿔 쓴다
SECRETS = pathlib.Path(tempfile.mkdtemp(prefix="swarm-"))
for file in (HERE / "secrets").iterdir():
    shutil.copy(file, SECRETS)
for file in SECRETS.glob("*.yaml"):
    file.write_text(file.read_text().replace("port: 900", "port: 930"))
RADIO = "--radio" in sys.argv  # 드론과 조장 사이를 나쁜 무선 (tools/radio.py) 으로


def leader(i):
    return start(f"leader{i}", HERE / "build/swarm_leader", "--name", f"leader{i}", "--port", (19300 if RADIO else 9300) + i, "--config", SECRETS / f"leader{i}.yaml", "--color", ["", "1,0.5,0.08", "0.15,0.55,1"][i])


def ring(n, x, z, radius, turn=0.0):
    return [[x + radius * math.cos(turn + 2 * math.pi * i / n), 2.0, z + radius * math.sin(turn + 2 * math.pi * i / n)] for i in range(n)]


def grid(n, x, z, step=0.8):
    return [[x + (i % 6 - 2.5) * step, 2.0 , z + (i // 6) * step] for i in range(n)]


def order(name, units, scenes, **more):
    text = json.dumps({"id": f"{name}-{time.time()}", "units": units, "scenes": scenes, **more})
    subprocess.run([HERE / "build/swarm_order", "--config", SECRETS / "viz.yaml"], input=text, text=True, check=True)


def rows():
    with open(REPORT) as file:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(file) if row["error_max"]]


def wait(test, seconds, what):
    begin = time.time()
    while time.time() - begin < seconds:
        last = rows()[-1:] if REPORT.exists() else []
        if last and test(last[0]):
            return time.time() - begin
        time.sleep(0.1)
    raise SystemExit(f"{what}: {seconds} 초 안에 안 됐다. 기록: {OUT}")


def main():
    for old in OUT.glob("*.log"):
        old.unlink()
    REPORT.unlink(missing_ok=True)
    if RADIO:
        start("radio", sys.executable, HERE / "tools/radio.py", "9301:19301", "9302:19302")
    one, two = leader(1), leader(2)
    start("simulator", HERE / "build/swarm_simulator", "--config", HERE / "configs/simulator.yaml", "--world", HERE / "configs/simulator/worlds/night.yaml", "--devices", HERE / "configs/simulator_devices.yaml", "--drone", HERE / "configs/drone.yaml", "--squad1", SECRETS / "squad1.yaml", "--squad2", SECRETS / "squad2.yaml", "--headless", "--report", REPORT, *(a for a in sys.argv[1:] if a != "--radio"))
    table = [("드론 48 대가 자기 조장에게", wait(lambda r: r["leader1"] == 24 and r["leader2"] == 24, 40, "붙기"))]
    everyone = [f"drone{i:02}" for i in range(1, 49)]  # 두 조가 한 그림을 같이: 길이 가장 많이 엇갈린다
    order("show", everyone, [{"points": ring(48, 0, 6.5, 5.6), "hold": 2}, {"points": grid(48, 0, 2.5, 0.9), "hold": 2}], loop=True, speed=2.0)
    time.sleep(12)
    marks = {}

    def step(what, act, test):
        marks[what] = time.time()
        act()
        table.append((what, wait(test, 30, what)))
        time.sleep(6)

    all_in_two = lambda r: r["leader2"] == 48
    halves = lambda r: r["leader1"] == 24 and r["leader2"] == 24
    step("조장 1 을 죽임 → 48 대 모두 조장 2 에게", one.kill, all_in_two)
    step("조장 1 을 새로 켬 → 제자리로 (return: 5)", lambda: leader(1), halves)
    one = running[-1]
    step("조장 1 이 먹통 (SIGSTOP) → 조장 2 에게", lambda: one.send_signal(signal.SIGSTOP), all_in_two)
    step("먹통이 풀림 → 제자리로", lambda: one.send_signal(signal.SIGCONT), halves)
    for k in range(3):  # 가는 길의 다른 때에 다시
        time.sleep(1.3 * k)
        step(f"또 죽임 ({k + 1})", one.kill, all_in_two)
        step(f"또 켬 ({k + 1})", lambda: leader(1), halves)
        one = running[-1]
    data = rows()
    print(f"\n{'한 일':<44} 걸린 시간")
    for what, seconds in table:
        print(f"{what:<44} {seconds:5.1f} 초")
    flying = [r for r in data if r["wall"] > min(marks.values()) - 10]
    print(f"\n조장 없이 기다린 가장 긴 때: {longest(flying):.1f} 초 (계획대로 10 초까지 더 가고, 넘으면 다 같이 선다)")
    print(f"가장 가까웠던 두 드론: {min(r['nearest'] for r in flying) * 100:.0f} cm (몸이 닿는 거리 32 cm)")
    if max(r["error_max"] for r in flying) < 0.05:
        raise SystemExit(f"드론이 뜨지 않았다: 조장의 기록을 본다. {OUT}")
    calm = [r["error_mean"] for r in flying if r["lost"] == 0]
    print(f"조장이 있을 때 갈 자리와의 차이: 평균 {sum(calm) / len(calm) * 100:.0f} cm")
    print(f"기록: {OUT}")


def longest(data):
    best, begin = 0.0, None
    for row in data:
        if row["lost"] > 0:
            begin = begin if begin is not None else row["wall"]
            best = max(best, row["wall"] - begin)
        else:
            begin = None
    return best


if __name__ == "__main__":
    try:
        main()
    finally:
        shutil.rmtree(SECRETS, ignore_errors=True)
        for process in reversed(running):
            if process.poll() is None:
                process.send_signal(signal.SIGCONT)
                process.terminate()
        for process in running:
            try:
                process.wait(20)
            except subprocess.TimeoutExpired:
                process.kill()
