"""목록 (sources.yaml) 의 파일을 받는다: fetch.py <받을 폴더> [이름 ...]    저마다 새 빈 폴더에. 그림 · 글 · 메시만 푼다. 받은 것의 sha256 은 <받을 폴더>/sha256.yaml, 저장소의 sha256.yaml 과 다르면 멈춘다"""
import hashlib
import http.client
import json
import shutil
import sys
import tarfile
import time
import urllib.error
import urllib.request
import zipfile
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
SPARE = 60e9  # 남는 디스크가 이보다 적어지면 멈춘다
PLAIN = {".jpg", ".jpeg", ".png", ".bmp", ".json", ".txt", ".yaml", ".yml", ".csv", ".xml", ".obj", ".mtl", ".md"}  # 실행되는 것 · pickle 은 풀지 않는다


class Shop:
    def __init__(self, out: Path):
        self.out, self.known = out, yaml.safe_load((HERE / "sha256.yaml").read_text())

    def open(self, url, have=0):
        return urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": "dataset-fetch/1.0", "Range": f"bytes={have}-"}), timeout=120)

    def fetch(self, name: str, url: str) -> None:
        if (self.out / name).exists():
            return
        target = self.out / "files" / (name.replace("/", "__") + (Path(url).suffix if len(Path(url).suffix) < 9 else ".zip"))
        self.download(url, target)
        self.unpack(target, self.out / name)

    def gltf(self, name: str, url: str) -> None:
        """glTF 하나와 그 옆 파일 (Poly Haven): 색 그림만"""
        if (self.out / name).exists():
            return
        with self.open(url) as reply:
            one = json.load(reply)["gltf"]["1k"]["gltf"]
        part = self.out / f"{name}.part"
        self.download(one["url"], part / "model.gltf", name)
        for file, more in one["include"].items():
            if file.endswith(".bin") or "_diff_" in file:
                self.download(more["url"], part / Path(file).name, name)
        part.rename(self.out / name)

    def download(self, url, target, name=""):
        target.parent.mkdir(parents=True, exist_ok=True)
        part = target.with_name(target.name + ".part")
        while not target.exists():
            if self.whole(url, part):
                part.rename(target)
        with target.open("rb") as file:
            found = hashlib.file_digest(file, "sha256").hexdigest()
        key = f"{name}/{target.name}" if name else target.name
        if self.known.get(key, found) != found:
            raise SystemExit(f"{key}: sha256 {found}, expected {self.known[key]}")
        with (self.out / "sha256.yaml").open("a") as file:
            file.write(f"{key}: {found}\n")
        print(key, target.stat().st_size, flush=True)

    def whole(self, url: str, part: Path) -> bool:
        """이어 받는다. → 끝까지 받았나"""
        have = part.stat().st_size if part.exists() else 0
        try:
            with self.open(url, have) as reply, part.open("ab" if reply.status == 206 else "wb") as file:
                size = reply.headers["Content-Range"].split("/")[1] if reply.status == 206 else reply.headers["Content-Length"]
                if shutil.disk_usage(self.out).free - 2 * int(size or 0) < SPARE:
                    raise SystemExit(f"{part.name}: too little disk")
                shutil.copyfileobj(reply, file, 1 << 20)
                return size is None or file.tell() == int(size)
        except urllib.error.HTTPError:
            raise
        except (http.client.IncompleteRead, OSError) as error:
            print(f"{part.name}: {error!r}, goes on", flush=True)
            time.sleep(10)
            return False

    def unpack(self, target, folder):
        part = folder.with_name(folder.name + ".part")
        shutil.rmtree(part, ignore_errors=True)
        part.mkdir(parents=True)
        if target.suffix == ".zip":
            with zipfile.ZipFile(target) as archive:
                archive.extractall(part, [m for m in archive.namelist() if Path(m).suffix.lower() in PLAIN])
        elif target.suffix == ".tgz":
            with tarfile.open(target) as archive:
                archive.extractall(part, [m for m in archive if m.isfile() and Path(m.name).suffix.lower() in PLAIN], filter="data")
        part.rename(folder)


def main(out: Path, names):
    shop, listed = Shop(out), {name: one for group in yaml.safe_load((HERE / "sources.yaml").read_text()).values() for name, one in group.items()}
    for name in names or listed:
        one = listed[name]
        for each in one.get("names", [None]):
            place, url = f"{name}/{each}" if each else name, (one.get("file") or one["gltf"]).format(each)
            (shop.gltf if "gltf" in one else shop.fetch)(place, url)


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve(), sys.argv[2:])
