# packing_motion/meshes

## rg2/ — OnRobot RG2 그리퍼 (외부 파일)

| 항목 | 내용 |
|---|---|
| 파일 | `visual/{base_link,outer_knuckle,inner_knuckle,inner_finger}.stl` (화면용, 각 10000 삼각형), `collision/` 같은 이름 (충돌용, 578~1138 삼각형) |
| 출처 | [ABC-iRobotics/onrobot-ros2](https://github.com/ABC-iRobotics/onrobot-ros2) `onrobot_rg_description/meshes/rg2/` |
| 가져온 경로 | 이 PC의 사본 `~/cobot1_ws/ws_cobot_pjt/ws_dsr/src/onrobot-ros2` (저장소 `ahnisinc/cobot_rg2`에 포함된 onrobot-ros2), 바꾸지 않고 복사. 체크섬은 `rg2/SHA256SUMS` |
| 라이선스 | **MIT**, "Copyright (c) 2025 Antal Bejczy Center for Intelligent Robotics" — 원문 `rg2/LICENSE` (저장소에 넣고 다시 배포할 때 이 고지를 함께 둬야 함) |
| 관절 구조 | 같은 저장소 `onrobot_rg_description/urdf/onrobot_rg2_model_macro.xacro`의 관절 원점·축 → `config/packing.yaml`의 `gripper_model.joints_m`, `finger_joint_limits_rad` |
| 원본 계보 | onrobot-ros2 README: "inspired by Osaka-University-Harada-Laboratory/onrobot" (현재 UOsaka-Harada-Laboratory/onrobot, 역시 MIT, "Copyright (c) 2022 Takuya Kiyokawa") |

주의
- 두 저장소 모두 **메시를 OnRobot 공식 CAD에서 가져왔는지, 직접 만들었는지 밝히지 않았습니다.** 메시에 따로 적용되는 조건도 적혀 있지 않아 저장소 전체 MIT 라이선스를 따른다고 보고 넣었습니다.
- 제품 홍보·배포물에 쓰려면 OnRobot 공식 CAD(onrobot.com 다운로드, 사용 조건 별도)를 확인하세요.
- OnRobot 공식 CAD 파일은 이 저장소에 넣지 않았습니다 (다운로드에 로그인·약관 동의가 필요하고 재배포 조건을 확인하지 못함).
- 메시 기준 최대 벌림(손가락 안쪽 면 간격)은 104 mm로 RG2 사양 110 mm보다 작습니다. onrobot-ros2 제어 코드의 폭 공식(`widthToJointValue`)은 이 메시 간격보다 8.7 mm 넓게 계산됩니다. 화면·충돌은 메시 간격을 쓰고(`packing_motion/gripper.py`), 실물 RG2의 `get_width` 값이 어느 기준인지는 실측으로 확인해야 합니다.

## items/ — 상품 화면용 메시 (이 저장소에서 생성)

`packing_motion/item_meshes.py`가 numpy로 만든 STL이며, 외부 파일은 쓰지 않았습니다. 라이선스는 이 저장소의 라이선스를 따릅니다.

```bash
ros2 run packing_motion make_item_meshes                 # 설치된 패키지에서
python3 -m packing_motion.item_meshes --out meshes/items  # 소스 트리(packing_motion/)에서
```

| style | 모양 | 기준 치수 (mm) | 충돌 모양 | 쓰는 상품 (config `items.products`) |
|---|---|---|---|---|
| can_rim | 낮은 원통 + 윗면 테두리 | 85×85×40 | CYLINDER | 참치캔 |
| beverage_can | 원통 + 어깨 + 테두리 | 66×66×122 | CYLINDER | 콜라, 사이다, 생수 |
| cup | 뿔대 + 테두리 | 100×100×110 | CYLINDER | 컵라면 |
| rounded_can | 모서리 둥근 직육면체 캔 | 100×60×55 | BOX | 스팸 |
| gable_carton | 직육면체 + 박공 지붕 | 48×48×120 | BOX | 소형 우유팩 |
| thin_box | 얇은 직육면체 | 90×55×30 | BOX | 비누, 초콜릿, 쿠키, 빼빼로 |
| pillow_bag | 끝이 납작하고 가운데가 볼록한 베개 | 150×115×55 | BOX (외접) | 과자 봉지 |
| tissue_pack | 직육면체 + 윗면 가운데 구멍 | 105×55×25 | BOX | 미니 티슈 |
| egg_carton | 직육면체 + 윗면 볼록한 칸 2×5 | 110×60×75 | BOX (외접) | 계란 모형 용기 |
| box | 직육면체 | 100×100×100 | BOX | 모양 정보 없는 상품 |

- 메시는 기준 치수로 한 번 만들고, RViz Marker가 상품 치수/기준 치수 비율로 늘려 그립니다.
- 색과 상품→모양 대응은 `config/packing.yaml`의 `items`에서 바꿉니다.
- 모양이나 기준 치수를 바꾸면 위 명령으로 다시 만듭니다.
