[English](README.md) · 한국어

# my-app: 내 앱의 출발점

터틀봇3 와플 파이 (OpenCR 바퀴 · IMU, LDS-03 라이다) 가 달리고, 지도를 만들고, 내가 쓴 노드 하나를 돌린다. 로봇과 시뮬레이터에서 같은 엔진이 돌고 장치만 다르다.

## 돌려 보기

```bash
./run-simulator.sh     # 시뮬레이터 속의 앱: 창이 뜨고 W A S D 로 몬다
./run-viz-web.sh       # 두 번째 터미널에서. 그리고 여는 주소: http://localhost:8080/
./build/srf/srf topic echo nearest_obstacle   # 세 번째 터미널에서: 내 노드가 하는 말
```

로봇에서는 `./run-real.sh` (못 찾으면 `--opencr PORT`, `--lidar PORT`). 시뮬레이터에서만 확인했다.

## 어디에 무엇이 있나

```text
my-app/
  CMakeLists.txt  build.sh  run-real.sh  run-simulator.sh  run-viz-web.sh
  configs/     app.yaml · robots/ (로봇마다 파일 하나) · worlds/
  engine/      app.hpp · engine.hpp · engine.cpp (어떤 노드가 어떤 설정으로 도는지) · nodes/ (내 노드마다 폴더 하나) · description/ (URDF + meshes)
  real/        main.cpp: 로봇에서, 진짜 장치
  simulator/   main.cpp: PC 에서, 시뮬 장치 · world/
  viz/web/     main.cpp: 웹 화면
  firmware/    OpenCR 보드의 프로그램
  artifacts/   앱이 만드는 지도 · 파일 (git 에 안 넣는다)
```

이 저장소의 앱은 모두 이 모양이다. 로봇 설정 · 월드 · 디스크립션 · 펌웨어는 **이 앱만의 복사본**이다: 마음껏 고쳐도 다른 앱은 그대로다.

## 내 것으로 만들기

1. 폴더를 복사하고 라이브러리를 넣는다. srf-examples 안에서 쓸 때는 건너뛴다: `libs/` 가 없으면 `../../libs` 를 쓴다.

```bash
cp -R srf-examples/templates/my-app my-app && cd my-app && git init
for lib in srf-engine srf srf-mux srf-control srf-tf srf-map srf-localization srf-point-cloud-reconstruction srf-cartographer srf-nav srf-viz srf-teleop opencr-srf lds03-srf srf-simulator; do
  git submodule add https://github.com/dooboostore-robotics/$lib.git libs/$lib
done
```

2. 내 이름을 붙인다:

```bash
name=sweeper   # 영문 · 숫자 · _
grep -rlI my_app . --exclude-dir=libs --exclude-dir=build --exclude-dir=.git | while read -r file; do sed -i.bak "s/my_app/$name/g" "$file" && rm "$file.bak"; done
mv engine/description/my_app_description "engine/description/${name}_description"
```

3. 내 노드: `engine/nodes/nearest/` 를 복사하고, `.cpp` 를 `CMakeLists.txt` 의 `my_app_engine` 에, `add(...)` 한 줄을 `engine/engine.cpp` 에 더한다.
4. 라이브러리 더하기: `CMakeLists.txt` 의 `foreach(lib ...)` 에 이름, `target_link_libraries` 에 타깃, `engine/engine.cpp` 에 노드. 내비게이션의 보기는 [examples/twin/engine/engine.cpp](../../examples/twin/engine/engine.cpp) 의 `add_navigation`. 패널은 `viz/web/main.cpp` 에 더한다.
5. 다른 로봇: `engine/description/`, `configs/robots/`, 그리고 `real/main.cpp` · `simulator/main.cpp` 의 장치.
