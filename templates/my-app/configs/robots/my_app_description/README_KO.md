[English](README.md) · 한국어

# my_app_description

ROBOTIS TurtleBot3 와플 파이를 srf-simulator (`libs/srf-simulator/data/robots/robotis/turtlebot3_description/`) 에서 **일부러 복사한 것**이다. 다른 로봇을 건드리지 않고 이 로봇만 고칠 수 있다. URDF 가 부르는 메시는 모두 여기 있고, `package://` 는 모두 `my_app_description` (`configs/app.yaml` 의 `packages` 한 줄) 를 가리킨다. 저절로 다시 만드는 것은 없다.

| 폴더 | 든 것 |
|---|---|
| `urdf/turtlebot3_waffle_pi.urdf` | 링크, 관절, 충돌 모양. 움직이는 법 (모터, 잡음) 은 `configs/simulator/robots/turtlebot.yaml` |
| `meshes/turtlebot3_waffle_pi/` | 차체, 바퀴 둘, 라이다 |

URDF 와 메시는 ROBOTIS 의 것이다 (Apache License 2.0): https://github.com/ROBOTIS-GIT/turtlebot3
