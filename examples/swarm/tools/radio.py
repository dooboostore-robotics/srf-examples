#!/usr/bin/env python3
"""나쁜 무선: 드론과 조장 사이의 공유기 자리에서 바이트를 그대로 넘기되 늦추고, 가끔 한 연결을 통째로 막는다 (TCP 라 무선에서 잃은 것은 늦음으로 나타난다)
  ./tools/radio.py 9001:19001 9002:19002 --delay 0.01 --jitter 0.03 --every 60 --outage 0.3 2.0     듣는 포트:조장의 진짜 포트"""
import argparse
import asyncio
import random

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("ports", nargs="+")
parser.add_argument("--delay", type=float, default=0.01, help="s")
parser.add_argument("--jitter", type=float, default=0.03, help="s: 가장 많이 더 늦는 것")
parser.add_argument("--every", type=float, default=60, help="s: 연결마다 평균 이만큼에 한 번 막힌다")
parser.add_argument("--outage", type=float, nargs=2, default=[0.3, 2.0], help="s: 막히는 시간")
args = parser.parse_args()
outages = 0


async def carry(reader, writer, blocked):
    loop = asyncio.get_running_loop()
    queue = asyncio.Queue(1000)

    async def read():
        try:
            while data := await reader.read(65536):
                await queue.put((loop.time() + args.delay + random.uniform(0, args.jitter), data))
        except OSError:
            pass
        await queue.put(None)

    task = asyncio.create_task(read())
    try:
        while (item := await queue.get()) is not None:
            await asyncio.sleep(max(0, item[0] - loop.time(), blocked[0] - loop.time()))
            writer.write(item[1])
            await writer.drain()
    except OSError:
        pass
    finally:
        task.cancel()
        writer.close()


async def outage(blocked):
    global outages
    while True:
        await asyncio.sleep(random.expovariate(1 / args.every))
        blocked[0] = asyncio.get_running_loop().time() + random.uniform(*args.outage)
        outages += 1
        print(f"outages: {outages}", flush=True)


async def serve(near, far):
    async def join(reader, writer):
        try:
            up_reader, up_writer = await asyncio.open_connection("127.0.0.1", far)
        except OSError:
            writer.close()
            return
        blocked = [0.0]
        noise = asyncio.create_task(outage(blocked))
        ways = [asyncio.create_task(carry(reader, up_writer, blocked)), asyncio.create_task(carry(up_reader, writer, blocked))]
        await asyncio.wait(ways, return_when=asyncio.FIRST_COMPLETED)
        for task in (*ways, noise):
            task.cancel()

    async with await asyncio.start_server(join, "127.0.0.1", near) as server:
        await server.serve_forever()


async def main():
    await asyncio.gather(*(serve(*map(int, pair.split(":"))) for pair in args.ports))

try:
    asyncio.run(main())
except KeyboardInterrupt:
    pass
