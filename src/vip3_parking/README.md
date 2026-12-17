# vip3_parking

주차에 필요한 **차량 상태·기어, 제공 GT·좌표 변환, 결과 평가**와 MORAI 후방주차 미리보기를 제공한다.

[실행 명령](../../docs/commands.md#packages) · [좌표·단위 계약](../../docs/system/design.md) · [제공 GT](data/katri/README.md)

| 위치 | 역할·담당 |
|---|---|
| `scripts/state_node.py`, `src/vip3_parking/state.py` | Ego→상태·odom. 김동현 배선, 강도균 소비 |
| `scripts/gear_node.py` | 기어·External 제어 모드 서비스. 김동현 배선, 강도균 요청 정책 |
| `src/vip3_parking/gt.py`, `data/katri/` | 원본 polygon을 ID로 조회. 강도균 사용, 안승현 좌표 확인 |
| `src/vip3_parking/frames.py` | 명시한 두 CRS·원점 간 변환. 정합을 자동 추정하지 않음 |
| `src/vip3_parking/evaluation.py` | 칸 내 주차·오차·충돌 평가. 강도균 구현, 장원태 결과 활용 |
| `src/vip3_parking/freshness.py` | 단조 시계 기준 수신 경과 계산 |

## 실행과 인터페이스

```bash
roslaunch vip3_parking vehicle.launch start_gear_node:=false
# 기어 서비스를 포함하는 대체 실행. 기본값은 External 모드 전환 요청
roslaunch vip3_parking vehicle.launch
# 서비스는 준비하되 시작 시 External 전환을 하지 않는 대안
roslaunch vip3_parking vehicle.launch set_external_on_start:=false
```

| 노드 이름 | 입력 | 출력 / 서비스 |
|---|---|---|
| `vip3_ego_state` | `/Ego_topic` | `/vehicle/state`, `/vehicle/odom`; 선택 map→base_link TF |
| `vip3_gear` | `/Service_MoraiEventCmd` | `/vehicle/gear`, `/vehicle/morai_ready`, `/vip3_gear/set_gear` |

노드 이름·토픽·메시지·서비스는 통합 전과 같다. `publish_map_tf=false`로 MORAI TF 중복을 피하고, `stamp_mode=source`는 0 timestamp를 거부한다. `receive`는 수신 시각 사용을 명시한 개발 옵션이다. heading·각속도는 deg→rad, 상태 속도는 m/s다. 기본 `velocity_is_body_frame=true`, `signed_speed=true`이며 실제 이동으로 축과 부호를 확인해야 한다.

기어 코드는 P=1/R=2/N=3/D=4다. 상태 노드는 `/ctrl_cmd`를 발행하지 않는다. `vehicle.launch` 실행은 경로 추종 시작을 뜻하지 않는다.

## MORAI 후방주차 칸 선택

기본 SVM을 켠 상태에서 저장소 루트의 `./scripts/reverse_parking.sh`를 실행한다. 옆 폴더 `~/ERP42_MORAI_vision_v4`의 HSV 검출기, 경로 탐색기, Stanley 추종기를 사용한다. 참고 폴더가 다른 위치면 `VIP3_PARKING_REFERENCE`로 지정한다.

창에서 번호가 붙은 오른쪽 칸을 클릭하거나 번호 키를 누른다. 파란색은 전진, 초록색은 후진 경로다. 미리보기의 기본 깊이 5.1m와 통로 폭 7m는 계획을 확인하기 위한 가정이다. 현재 SVM에서 칸 뒷선이 화면 밖이면 도색으로 칸 깊이를 측정할 수 없다.

MORAI에서 움직이는 시험은 정지 상태에서 실제 칸 깊이·진입 통로 폭·Ego 기준점에서 후륜축까지의 거리·조향 부호를 확인한 후 아래처럼 실행한다. `vehicle.launch`로 VIP3 기어 노드를 띄우고, MORAI Network에서 `/Ego_topic`, `/Object_topic`, `/ctrl_cmd`, `/Service_MoraiEventCmd`가 연결돼 있어야 한다.

현재 MORAI 26.R1.H3 Ioniq5에서 정차·제동 상태로 확인한 조향 입력은 정규화값이다. `front_steer=+0.25`에서 `front_steer_angle=-10°`, `+0.50`에서 `-20°`가 들어왔으므로 이 환경에서는 `STEER_SIGN=-1`을 사용한다. 저속 전·후진 선회에서 추정한 등가 축거 `3.56m`를 경로·추종 모델에 쓰고, 차체 외곽은 기존 제원을 사용한다.

```bash
./scripts/reverse_parking.sh --enable-motion \
  --slot-depth "$SLOT_DEPTH_M" --aisle-width "$AISLE_WIDTH_M" \
  --ego-rear-offset "$EGO_TO_REAR_M" --steer-sign "$STEER_SIGN"
```

칸을 고른 뒤 정지 상태에서 **S**를 눌러 시작한다. 위치·방향 추종 오차로 멈추면 **R**이 정차 위치에서 같은 칸으로 새 경로를 계산한다. 새 경로를 확인하고 **S**로 출발한다. **X**는 제동하고 현재 계획을 지우며 **Q**는 창을 닫는다. 경로는 빈 통로·주차칸 기하를 사용하고 MORAI 객체 목록으로 남은 경로를 검사한다. 입력이 끊기거나 기어가 다르거나 경로에서 벗어나면 제동한다. 한 MORAI 장면의 1번 칸에서 전·후진 추종을 확인했다. 정지 후 추정한 최소 차체 여유가 계획 여유 10cm보다 작아 해당 시험에서는 P 전환을 별도로 요청했다.

진입 중 통로 여유는 차체와 사이드미러 구간을 따로 계산한다. 미러 구간은 차량 상면 그림에서 보수적으로 잡은 범위다. 2cm 미만이면 제동하며, **R**로 같은 칸의 새 경로를 요청할 수 있다. 정차 위치에 따라 짧게 전진해서 정렬한 뒤 다시 후진한다. 화면의 주차칸 외곽은 센서 영상과 설정 깊이를 사용한 추정값이다.

새 칸을 선택할 때 차량 자세 이력에서 SVM 프레임 시각의 자세를 찾아 맵 좌표에 저장한다. 시각 정합이 어려우면 최근 수신 구간에서 정차와 자세 일관성이 확인된 경우에만 대체한다. 이후 경로 시작·추종·같은 칸 재계획은 이 좌표와 최신 차량 상태를 사용한다. SVM 영상이 끊겨도 고정 경로의 추종은 계속되며, 차량 자세가 끊기거나 리셋되면 제동한다. `/vehicle/morai_ready`는 External 및 일시정지 해제를 확인한 동안만 주행을 허용한다.

주행 중에는 노란 입구선과 후보 번호를 숨긴다. 마지막 후진 구간에서 차량이 칸 안에 들어와 정지 허용 오차에 도달하면 제동하고, 완전히 정지한 뒤 P를 요청한다. P 확인 후 `PARKING COMPLETE | Gear P`가 화면과 ROS 로그에 남는다. **X**로 완료 화면을 지우고 칸 선택으로 돌아간다.

구간 끝에서는 조향 제어기의 기준점과 별도로 실제 후륜축이 끝점에 도착했는지 확인한다. 조향 기준점만 먼저 끝에 닿으면 감속해 접근한다. 방향 오차가 작은 횡이탈에는 감속 상태에서 최대 3초간 보정할 시간을 준다. 끝점을 놓치거나 보정이 끝나지 않으면 정차한 뒤 기존 경로의 남은 구간으로 재접속을 시도한다. 접속이 어려우면 같은 칸의 경로를 다시 계산한다. 자동 복구는 최대 두 번이며, 경로·차량 상태·장애물 확인을 통과하면 이어서 주행한다. 재계획이 실패해도 이전 경로를 회색으로 표시한다. **X**로 복구를 취소하고 새 칸을 선택할 수 있다.

## GT와 평가

호스트에서 `python3 tools/inspect_parking_gt.py --id A5256W000008`로 확인한다. Python에서는 `from vip3_parking.gt import load_spaces`, `from vip3_parking.evaluation import evaluate_parking`을 사용한다. catkin 환경 없이 쓸 때는 `PYTHONPATH=src/vip3_parking/src`를 지정한다.

`parking_space_set.json`은 원본 31개 레코드·CRLF·SHA-256을 유지한다. `width/length/angle` 기본값 대신 points로 형상을 계산하며 입구 방향·현재 맵 정합은 별도 확정한다. 평가 함수의 비직사각형/진입 방향 한계는 [데이터 문서](../../docs/system/data.md)에 있다.

## 정리 범위

기존 `vip3_vehicle_state`, `vip3_hd_map`, `vip3_eval`의 필요한 기능을 합쳤다. 전체 MGeo 도로망·차선·표지·RViz 표시, GPS/IMU 변환, 수동 주차칸 fallback은 제거했다. 삭제 코드는 Git 이력에 남는다. 보정 SVM과 GCN 입력을 이 패키지에 섞지 않는다.
