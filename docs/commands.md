# 실행 명령 모음

기준일 **2026-11-12**. 팀원이 구현한 실행법은 이 문서에 모은다. **주차 기본 컨테이너는 `vip3-parking-ros`, 이미지 `vip3/parking-ros:noetic`, ROS Noetic**이다. 기본 이미지에는 PyTorch/CUDA가 없다.

| 목적 | 바로가기 |
|---|---|
| 처음 설치·컨테이너 생성 | [환경 구성](#setup) |
| 매번 연결·센서 hz 확인 | [bridge](#bridge) |
| SVM 표시·마스크 검사·저장 | [SVM](#svm) |
| 수집·bag 감사·재생 | [데이터](#collection) |
| 상태·기어·GT·평가 | [개발 패키지](#packages) |
| GCN 주차칸 추론 | [GCN](#gcn) |
| 종료·점검·추가 양식 | [운영](#operations), [작성 규칙](#contributing) |

`호스트`는 WSL/리눅스 터미널, `컨테이너`는 `docker exec`로 들어간 터미널이다. 호스트의 `./scripts/...`·`python3 tools/...`는 **저장소 루트 `2026-2-VIP3`**에서 실행한다. 상위 프로젝트 폴더에는 이 파일들이 없다. 컨테이너 입장 시 작업 위치는 `/root/ws`이므로 다시 `cd`할 필요 없다. `<...>`는 실제 값으로 바꿀 자리이며 그대로 실행하지 않는다.

<a id="setup"></a>
## 1. 환경 구성 — 호스트

Docker Engine 또는 Docker Desktop의 WSL 연동, Compose v2, Git, Python3가 필요하다. 기존 clone이 있으면 clone 단계는 생략한다.

```bash
git clone --recurse-submodules https://github.com/ahnsh03/2026-2-VIP3.git
cd 2026-2-VIP3
git submodule update --init --recursive

export VIP3_CONTAINER_NAME=vip3-parking-ros
export MORAI_BRIDGE_PORT=9090
./scripts/docker_ros_up.sh build       # 이미지 빌드·검증; 컨테이너 생성 아님
./scripts/docker_ros_up.sh up          # 컨테이너 생성/시작
./scripts/docker_ros_up.sh build-ws    # catkin 워크스페이스 빌드
./scripts/docker_ros_up.sh status
```

이미 생성된 컨테이너는 호스트의 어느 디렉터리에서든 아래처럼 시작하고 입장한다. `docker start`는 기존 포트 매핑을 유지한다. ROS·워크스페이스 환경은 interactive bash에 자동 적용된다. 빌드 직후 이미 열려 있던 셸은 `source /root/ws/devel/setup.bash`를 실행한다.

```bash
docker start vip3-parking-ros
docker exec -it vip3-parking-ros bash
```

repo는 `/root/ws`, 호스트의 형제 `../data`는 `/data`로 연결된다. 소스 변경은 즉시 보이며 메시지·패키지·설치 항목 변경 후에는 다시 `build-ws`한다. Dockerfile/의존성을 바꾼 경우에만 이미지를 다시 빌드한다.

### 이전 패키지 구조에서 갱신할 때

실행 중인 VIP3 노드를 종료한 뒤 **컨테이너**에서 한 번 실행한다. `--clean`은 이 워크스페이스의 생성된 build/devel/install 내용만 정리하며 소스·데이터에는 손대지 않는다. 이후 새 셸을 사용한다.

```bash
./scripts/build_ws.sh --clean -j2 -l2
source /root/ws/devel/setup.bash
```

SVM은 `vip3_perception svm.launch`, 수집은 `vip3_data record.launch`, 재생은 `vip3_data replay.launch`, snapshot은 `vip3_data snapshot.launch`로 변경됐다. 토픽과 기존 ROS 노드·서비스 이름은 유지한다.

### 팀 공통 연결 설정

**MORAI 센서·네트워크, Docker 포트 매핑, rosbridge는 모두 9090을 사용한다.** `config/morai/`의 공유 Sensor/Network JSON을 그대로 Import한다.

| 설정 위치 | 값 |
|---|---|
| MORAI 카메라 4개와 Network Settings의 Ego-0 | ROS, IP `127.0.0.1`, Port `9090` |
| Docker | 호스트 `127.0.0.1:9090` → 컨테이너 `9090` |
| rosbridge | 컨테이너에서 `0.0.0.0:9090` 대기 |

연결이 안 되면 아래 진단 순서대로 확인하고, 해결되지 않으면 오류와 로그를 안승현에게 공유한다.

<a id="bridge"></a>
## 2. MORAI 연결과 진단

**터미널 A / 컨테이너** — 실행 상태를 유지한다.

```bash
./scripts/rosbridge.sh
```

MORAI에서 `R_KR_PR_K-city_2025`, `2023_Hyundai_ioniq5`를 선택한다. [Sensor JSON](../config/morai/261110_VIP3_Sensor_26.R1.H3.json)과 [Network JSON](../config/morai/261110_VIP3_Network_26.R1.H3.json)을 Import하고, 네트워크·카메라 ROS **Connect → Play**를 누른다. 접속 주소는 Windows `127.0.0.1:9090`이다.

**bridge가 먼저 실행된 뒤 Connect한다.** 서버가 꺼진 상태에서 먼저 Connect했거나 bridge를 재시작했다면 MORAI의 연결을 Disconnect → Connect한다. 카메라 4개와 Network Settings의 Ego-0 연결은 별도이므로 둘 다 확인한다.

기본 **5초마다** 카메라·상태의 수신율, 마지막 수신 이후 시간, `OK/MISSING/STALE` 진단이 출력된다. 측정 hz는 설정 hz와 다를 수 있다. 진단 주기는 시작할 때 변경한다.

```bash
# 대체 실행: 10초마다 요약
MORAI_TOPIC_LOG_INTERVAL=10 ./scripts/rosbridge.sh
# 대체 실행: 요약 노드 끄기
MORAI_TOPIC_MONITOR=false ./scripts/rosbridge.sh
```

**터미널 B / 컨테이너** — bridge가 실행된 뒤 확인한다.

```bash
python3 scripts/verify_morai_topics.py --duration 15 --profile runtime
python3 scripts/verify_morai_topics.py --duration 15 --profile cameras --json-out /data/sensor-check.json
rostopic hz /cam_front/image_jpeg/compressed
# Ctrl+C 후 다른 view도 확인
rostopic echo -n 1 /Ego_topic
./scripts/diagnose_morai_rosbridge.sh
```

호스트 저장소 루트에서는 `./scripts/docker_ros_up.sh check`로 포트 매핑·도달 상태를, `./scripts/docker_ros_up.sh verify 15`로 수신을 확인한다. `MISSING`이면 MORAI의 네트워크·각 카메라 Connect/Play, 프리셋 토픽과 포트부터 확인한다.

수신 상태별로 다음을 확인한다. 9090이 rosbridge 기본 접속 포트이며 네 카메라와 차량 네트워크는 같은 포트를 사용하고 토픽 이름으로 구분한다.

| 관측 | 확인·조치 |
|---|---|
| 컨테이너 정지 또는 포트 매핑 불일치 | 컨테이너 시작과 호스트·컨테이너의 9090 매핑 확인 |
| 클라이언트 0, 모든 토픽 MISSING | bridge listen·Windows 접속 경로, MORAI의 Connect/Play 확인 |
| 카메라 4개는 OK, `/Ego_topic` 발행자 없음 | Network Settings의 Ego-0 ROS 주소·토픽과 Disconnect → Connect 확인 |
| 토픽은 있지만 수신 0 또는 STALE | Play/일시정지·해당 송신 항목 확인 |

2026-11-12 한 PC에서 기본 9090, 카메라 약 10Hz·1280×960, 차량 상태 약 44.5Hz(설정 50Hz)를 확인했다. [측정 원본과 해결 과정](notes/261112-integration.md). 다른 PC의 포트 예약 여부·수신율은 별도 확인한다.

직접 launch를 사용할 때 아래는 **스크립트 대신** 실행한다. 같은 포트에 bridge를 두 번 띄우지 않는다.

```bash
roslaunch vip3_bringup morai_rosbridge.launch port:=9090 monitor_interval:=5
```

<a id="svm"></a>
## 3. SVM 화면과 진단

**터미널 B / 컨테이너**, 4카메라 수신 후:

```bash
roslaunch vip3_perception svm.launch
```

**터미널 C / 컨테이너** — WSLg/X 표시 환경에서:

```bash
vip3-ros-gui rqt-image /perception/svm/panel
# 아래는 다른 화면을 볼 때의 대안
vip3-ros-gui rqt-image /perception/svm/preview/compressed
rqt_image_view --clear-config /perception/svm/valid_mask _image_transport:=raw
```

기본 출력 상한은 **10Hz**다. 필요하면 `roslaunch vip3_perception svm.launch publish_hz:=5`로 낮춘다. 센서 JSON이나 보정값을 바꿀 필요는 없다.

`panel`은 네 원본과 SVM·격자를 합친 화면이다. 검은 화면이면 bridge 진단, JPEG 해상도/frame, 네 영상의 시각차를 먼저 확인한다. 헤드리스 환경에서는 아래 저장 결과로 확인한다.

카메라별 timestamp 차이와 입력 age(stale) 검사를 무시하고 각 카메라의 마지막 수신 프레임으로 합성하려면 `svm_unsynced.launch`를 사용한다. 기본 설정은 640×480 입력이며, 먼저 MORAI에서 [저해상도 센서셋](../config/morai/261115_VIP3_Sensor_26.R1.H3_640x480.json)을 Import하고 Connect → Play한다. 센서 위치·각도는 기존 1280×960 정본과 같고 출력 해상도만 절반이다. 아직 프레임을 한 번도 받지 못한 카메라는 `NO FRAME` 검은 입력으로 대체한다. 수신이 멈춘 카메라의 오래된 영상도 계속 합성될 수 있어 움직이는 장면에서는 경계 어긋남·이중상 또는 현재와 다른 화면이 나타날 수 있다. 기본 SVM과 같은 출력 토픽을 쓰므로 기존 SVM을 종료한 뒤 실행한다.

```bash
roslaunch vip3_perception svm_unsynced.launch
```

**기존 SVM을 Ctrl+C로 끝낸 뒤** 대체 실행한다. 같은 이름의 SVM 노드를 중복 실행하지 않는다.

```bash
roslaunch vip3_perception svm.launch \
  vehicle_overlay:=false vehicle_mask:=false \
  save_dir:=/data/svm_checks/no_mask_01
```

첫 유효 묶음 한 번을 저장한다. 새 실험은 다른 디렉터리를 사용한다.

| 파일 | 용도 |
|---|---|
| `front.png`, `rear.png`, `left.png`, `right.png` | 사용한 원본 영상 |
| `svm_panel.png`, `svm_preview.png` | 사람이 보는 진단 결과 |
| `svm_projection.png` | 그림·문구 없는 투영; 차체 마스크는 적용 |
| `svm_unmasked.png` | `vehicle_mask:=false`에서만 저장하는 마스크 해제 투영 |
| `valid_mask.png`, `config.yaml`, `capture.json` | 유효 영역·설정·영상 시각·보간 자세·투영 상태 |

기본 `261213_kcity_right_flat_preview`는 **두 평지 정차 장면에서 우측 카메라 각도·위치를 조정한 preview**다. clean BEV 토픽은 인지 입력 배선용이며 학습 적합성이나 보정 정확도를 보증하지 않는다. 마스크를 꺼도 차체 영역이 관측 가능한 지면으로 바뀌지 않는다. 기본 차량 그림을 다시 보려면 첫 명령으로 재시작한다.

호스트 저장소 루트에서도 `./scripts/docker_ros_up.sh bridge`, `svm`, `view`를 **각 터미널에서 하나씩** 실행할 수 있다.

<a id="svm-calibration"></a>
### SVM 자세·렌즈·정합 검사

**컨테이너 `/root/ws`**, SVM 실행 중 상태 확인:

```bash
rostopic echo /perception/svm/status
rostopic hz /perception/svm/preview/compressed
```

status의 `timing`에서 `input_age_ms`, `maps_ms`, `processing_ms`, `received_to_publish_ms`를 확인한다. 이 값은 로컬 수신 이후 시간이며 MORAI/네트워크/GUI 전체 지연이 아니다. 약 5초 주기 로그에도 출력한다. [성능 재현과 해석](system/svm-performance.md).

`calibration_profile: 261213_kcity_right_flat_preview`, `projection_surface_offset_m: 0.01`이 현재 기본값이다. `/perception/svm/status`의 `calibration_profile`로 적용 여부를 확인한다. 센서 JSON을 다시 Import할 필요는 없으며 SVM만 재시작한다.

`GROUND VISION`은 영상으로 추정하거나 유지한 지면, `GROUND ASSUMED`는 가정 지면이다. status의 `ground_refinement`에 근거와 거절 이유가 나온다. `pose compensated`는 자세·촬영 시차 반영을 뜻하며 렌즈/지면 보정 완료 판정이 아니다. 현재 MORAI quaternion 어댑터와 지면 가정은 [보정 문서](system/svm-calibration.md)에 설명했다.

앞에서 저장한 묶음을 **새 출력 경로**로 재생한다. 첫 명령은 저장된 평면·카메라 상대 자세를 그대로 적용하고, 두 번째는 정적 투영과 비교한다.

```bash
python3 tools/svm/replay.py /data/svm_checks/no_mask_01 \
  --output-dir /data/svm_checks/replay_01
python3 tools/svm/replay.py /data/svm_checks/no_mask_01 --static \
  --output-dir /data/svm_checks/static_01
```

`--config <새 YAML>`은 저장된 자세·시차를 유지하고 렌즈를 비교한다. 가정 지면에만 새/기존 투영면 오프셋 차이를 더하며, 영상 추정 지면은 그대로 쓴다. 자세 변환 규칙이 다른 프로필은 잘못된 비교를 막기 위해 거절한다. v1 캡처를 v2로 검사하려면 새 프로필로 다시 수집해야 한다. `--static`은 자세를 생략한 렌즈 비교용이다. `--config` 없는 재생은 당시 평면을 그대로 사용하며 영상 지면을 다시 추정하지 않는다.

각 카메라의 `*_warped.png`, `svm_projection.png`, `valid_mask.png`와 재생 조건을 저장한다. 이전 캡처에 `projection_state`가 없으면 `--static`만 가능하다.

실측 대응점 JSON을 준비한 뒤 후보를 추정한다. **아래 observations.json은 직접 작성해야 하는 입력**이며 형식·분할 규칙은 보정 문서를 따른다.

```bash
python3 tools/svm/calibrate.py \
  --observations /data/calibration/observations.json \
  --output /data/calibration/candidate.yaml \
  --report /data/calibration/report.json
# 후보 파일이 생성된 경우 기존 SVM을 Ctrl+C로 종료한 뒤 비교 실행
roslaunch vip3_perception svm.launch config:=/data/calibration/candidate.yaml
```

원본 설정과 기존 결과는 덮어쓰지 않는다. 기준 미달이면 report만 생성하고 종료 코드 2를 반환한다. 통과 후보도 다른 위치에서 검증한 뒤 정본에 반영한다.

<a id="collection"></a>
## 4. 원본 수집·감사·재생 — 김동현

bridge·MORAI 연결 후 **컨테이너**에서 실행한다. `scenario`와 `controller`는 녹화 필수 인자다. 날씨·시뮬 시간은 실제 설정을 적는다. run ID를 생략하면 자동으로 만들어 화면에 표시한다.

```bash
roslaunch vip3_data record.launch \
  profile:=parking_raw map_slug:=kcity2025 \
  scenario:=slot002_front controller:=manual weather:=sunny sim_hour:=11
```

Ctrl+C로 정상 종료해 bag과 메타데이터를 마감한다. 출력은 `/data/rosbags/raw/<run_id>/bags/*.bag`과 같은 run의 `metadata.yaml`이다. 수신 통계와 bag SHA-256은 이 metadata 안에 기록된다. 기본 여유 공간 기준 10GiB, 파일 분할 4GiB다. 평가용 object/collision도 담으려면 위 명령의 `profile:=parking_gt`를 선택하고 인지 입력과 분리한다.

```bash
python3 src/vip3_data/scripts/audit_bag.py \
  /data/rosbags/raw/<run_id> --strict \
  --json-out /data/analysis/<run_id>-audit.json
```

기본 camera rate 점검 기준은 8Hz다. run 전체·개별 파일 모두 검사 가능하며 rate·header 역행·bag/header 시차를 확인한다. 이 감사기는 JPEG 디코드 성공이나 네 RGB 카메라 사이의 묶음 시각차까지 검사하지 않는다. 그 부분은 SVM 재생 화면과 `capture.json`의 `span_ms`로 추가 확인한다.

불량 run은 녹화를 종료한 뒤 사유와 함께 `rejected/`로 옮긴다. 원본 bag은 삭제하지 않는다.

```bash
rosrun vip3_data reject_bag.py --run-id <run_id> --reason "camera dropout"
```

### 재생

실제 MORAI 송신을 Disconnect하고 live bridge·상태·제어 노드를 종료한 별도 ROS 세션에서 재생한다. live와 bag의 같은 토픽을 동시에 발행하지 않는다. bag에는 `/ctrl_cmd`도 포함될 수 있으므로 연결된 시뮬에 재생 명령이 전달되지 않게 한다.

```bash
# 터미널 A: /use_sim_time을 설정하고 일시정지 상태로 준비
roslaunch vip3_data replay.launch \
  bag_path:=/data/rosbags/raw/<run_id> required_profile:=parking_raw
# 터미널 B: SVM 등 소비자 준비
roslaunch vip3_perception svm.launch
# 터미널 C: 소비자가 준비된 뒤 재생 시작
rosservice call /vip3_bag_replay/start
```

GT 포함 bag은 명시적으로 `allow_simulator_gt:=true`를 추가한다. Ctrl+C로 종료하면 replay가 `/use_sim_time`을 복원한다.

### 간단한 snapshot

```bash
# ego만 보는 짧은 연결 확인
roslaunch vip3_data snapshot.launch \
  profile:=dry_run map:=R_KR_PR_K-city_2025 max_frames:=20
# 4어안+ego, 평가용 objects/collision 포함
roslaunch vip3_data snapshot.launch \
  profile:=parking_core map:=R_KR_PR_K-city_2025 max_frames:=30
```

`parking_core`는 5Hz latest-timer snapshot이며 정확한 네 영상 동기화를 보장하지 않는다. 출력은 `/data/datasets/<run_id>/`의 `meta.yaml`, `manifest.jsonl`, `summary.json`, 채널별 파일이다. 기존 run ID를 재사용하면 파일을 덮어쓸 수 있으므로 새 ID를 사용한다. 현재 제공하는 snapshot 프로파일은 `dry_run`, `parking_core` 두 개다.

### MORAI Capture Mode 수집

MORAI 캡처 기능으로 카메라 4대(1 front, 2 rear, 3 left, 4 right, 센서셋 261110은 각 1280×960)의 Intensity·Semantic·Instance PNG를 저장한다. 먼저 MORAI를 Play로 두고 카메라마다 Active List의 Sensor Capture Mode 버튼을 켠다. 그렇지 않으면 3종이 나오지 않는다.

```bash
# 컨테이너: /SaveSensorData를 0.5Hz로 20회 발행 (기본 capture_hz는 0.5)
roslaunch vip3_data capture.launch capture_hz:=0.5 max_captures:=20 run_id:=<run_id>
# 호스트 저장소 루트: 저장된 파일 검사 (필수)
python3 src/vip3_data/scripts/check_capture.py --run-id <run_id>
```

PNG는 MORAI가 `<MORAI>/MoraiLauncher_Win/SensorData/CAMERA_<ID>/<이름>_{Intensity,Semantic,Instance}.png`에 쓴다(WSL: `/mnt/c/MoraiLauncher_Win/MoraiLauncher_Win/SensorData`, 프레임당 12파일, Depth 없음). 스페이스바 캡처는 다른 위치(`.../MoraiLauncher_Win_Data/SaveFile/SensorData`)에 UTC 시각 이름으로 저장되므로 이 검사와 무관하다. `$VIP3_DATA/capture_runs/<run_id>/`에는 `meta.json`·`capture_manifest.jsonl`·`summary.json`만 남는다.

manifest의 `success=true`는 publish가 리턴했다는 뜻일 뿐 저장 확인이 아니다. `check_capture.py`는 프레임당 12파일의 존재·크기·PNG 헤더·해상도를 검사하고 문제가 있으면 종료 코드 1을 반환한다. 이 스크립트는 검사만 하며 파일을 복사·삭제하지 않는다(`--dry-run` 옵션은 받지만 동작은 같다). 종료 직후에는 마지막 프레임이 덜 쓰였을 수 있어 몇 초 뒤 검사하거나 `--skip-last 1`을 쓴다. 640×480 센서셋(261115)은 `image_width:=640 image_height:=480`을 함께 준다. 정지 상태 실측은 0.5Hz 누락 없음, 0.7Hz 10프레임 중 1개, 1.0Hz 10프레임 중 3개 누락이다. 차량이 움직일 때는 확인하지 않았다. 근거는 [작업 노트](notes/w12-donghyun.md)에 있다.

<a id="packages"></a>
## 5. 주차: 상태·기어·GT·평가 — 강도균·김동현

### 상태 관측

패키지 통합 이전 checkout을 사용했다면 먼저 [이전 구조 갱신 절차](#setup)에 따라 `./scripts/build_ws.sh --clean -j2 -l2` 후 새 셸을 사용한다. 상태·기어·GT·평가 코드는 `vip3_parking`에 모였으며 `/vehicle/*`, `/vip3_gear/set_gear` 이름은 유지한다.

```bash
# 컨테이너: 관측만, External 모드 전환 없음
roslaunch vip3_parking vehicle.launch start_gear_node:=false
rostopic echo -n 1 /vehicle/state
rostopic echo -n 1 /vehicle/odom
```

실행 중인 launch와 `rostopic`은 별도 터미널을 쓴다. source stamp가 0이면 노드가 거부한다. 필요한 개발 실험에서만 `stamp_mode:=receive`를 추가하고 수신 시각을 사용했다고 기록한다.

```bash
# 대체 실행: 기어 서비스까지 켬. 기본값은 External 제어 모드 전환 요청
roslaunch vip3_parking vehicle.launch
# External로 전환하지 않고 기어 노드를 준비할 때
roslaunch vip3_parking vehicle.launch set_external_on_start:=false
```

정차 상태에서 기어를 명시적으로 바꾸는 예:

```bash
rosservice call /vip3_gear/set_gear "{gear: 4}"  # D
rosservice call /vip3_gear/set_gear "{gear: 1}"  # P
```

코드는 P=1, R=2, N=3, D=4다. 응답 성공과 `/vehicle/gear`를 확인한다. 주차 제어 노드는 아직 없으며, 이 명령만으로 경로 추종은 시작되지 않는다.

### bringup과 TF

```bash
# 상태 관측을 bringup으로 켜는 대안; 위 vehicle.launch와 중복 실행하지 않음
roslaunch vip3_bringup vip3_bringup.launch static_tf:=false gear_node:=false
# MORAI가 카메라 TF를 발행하지 않는 별도 환경에서만
roslaunch vip3_bringup static_tf.launch
```

현재 MORAI의 `map→base_link`를 사용하며 `publish_map_tf` 기본값은 false다. 카메라 static TF도 같은 transform을 중복 발행하지 않는다. SVM만 볼 때는 이 bringup이 필요 없다.

### GT 읽기

```bash
# 호스트 저장소 루트 또는 컨테이너, ROS·전체 도로망 없이 실행
python3 tools/inspect_parking_gt.py
python3 tools/inspect_parking_gt.py --id A5256W000008 --id A5256W000009
```

원본 해시·31개 레코드 수·points 기반 크기와 방향을 확인한다. `--id`는 배열 순번이 아닌 정확한 `idx`다. 출력 angle은 180° 대칭인 긴 변 방향이며 입구/전방 진입을 정하지 않는다. 제공 좌표는 변경하지 않으므로 차량 pose와의 정합은 [데이터 문서](system/data.md)에 따라 확인한다. 전체 도로망·차선·RViz 지도 표시는 제거했다.

### 평가 함수와 메시지

`vip3_parking.evaluation`은 ROS 없는 평가 모듈이다. 실제 결과 데이터에 `evaluate_parking()`을 호출한다. 다음은 실행 확인용 테스트이며 실제 주차 성능 평가가 아니다.

```bash
PYTHONPATH=src/vip3_parking/src python3 -m unittest discover -s src/vip3_parking/test
rosmsg show vip3_msgs/VehicleState
rossrv show vip3_msgs/SetGear
rosmsg show morai_msgs/CtrlCmd
```

<a id="gcn"></a>
## 6. GCN 주차칸 추론 — 하수영

`vip3_perception`의 동기 SVM과 `svm_unsynced.launch` 모두 `/perception/svm/clean_bev/compressed`로 투영을 발행한다. unsynced 모드는 카메라별 최신 프레임의 시각 차를 무시하므로 화면·배선 확인 용도로만 쓴다. GCN 노드는 이 입력을 받아 `/perception/gcn/slots` JSON 및 `/perception/gcn/overlay/compressed`를 발행한다. upstream clone은 `../external/parking/gcn-parking-slot`에 두며 수정하지 않는다. Compose가 이를 `/root/external/parking/gcn-parking-slot`에 읽기 전용으로 마운트한다. 이미 만든 컨테이너에 새 mount를 적용하려면 호스트에서 `./scripts/docker_ros_up.sh up`을 다시 실행한다. 기본 checkpoint는 clone에 있는 `weights/checkpoint_epoch_200.pth`다. 기본 ROS Noetic 이미지에는 PyTorch와 GCN 추가 라이브러리가 없으므로 먼저 GCN 의존성을 설치한 호환 ROS/Python 환경을 준비한다.

```bash
# 저장소 루트에서 catkin 변경 반영 (필요 시)
./scripts/docker_ros_up.sh build-ws

# 터미널 A / 컨테이너: 동기 SVM. MORAI에는 정본 1280x960 Sensor JSON 사용
roslaunch vip3_perception svm.launch

# 터미널 B / 컨테이너: GCN. 이 launch process의 Python에는 torch와 upstream requirements가 필요
roslaunch vip3_perception gcn_slot_detector.launch \
  checkpoint:=/root/external/parking/gcn-parking-slot/weights/checkpoint_epoch_200.pth

# 터미널 C / 컨테이너 GUI: 슬롯 선분이 그려진 overlay 보기
vip3-ros-gui rqt-image /perception/gcn/overlay/compressed
```

먼저 컨테이너에서 `rostopic hz /perception/svm/clean_bev/compressed`로 입력을 확인한다. CUDA가 있으면 자동 선택되고 없으면 CPU다. 결과는 `rostopic echo -n 1 /perception/gcn/slots`로 확인할 수 있다. GUI 대신 이 명령으로도 입력 토픽을 볼 수 있다: `vip3-ros-gui rqt-image /perception/svm/clean_bev/compressed`. upstream 추론 입력은 512×512 BGR→float [0,1]이며 결과 슬롯은 BEV 픽셀·`base_link` 미터 좌표를 JSON으로 제공한다. 배선과 시각화 확인은 실제 MORAI 성능 검증을 뜻하지 않는다. [베이스라인 범위](project/baseline.md)

### NVIDIA GPU 사용

기본 컨테이너는 GPU를 할당하지 않는다. WSL2에서는 먼저 Windows NVIDIA 드라이버와 WSL GPU 지원을 확인하고, WSL 터미널에서 `nvidia-smi`가 동작해야 한다. 이후 저장소 루트에서 GPU override와 함께 컨테이너를 재생성한다. 이 과정에서 기존 컨테이너에 `pip`로 설치한 라이브러리는 사라지므로 CUDA PyTorch와 GCN 의존성을 새 컨테이너에 다시 설치한다.

```bash
docker compose -f docker/ros-noetic/docker-compose.yaml \
  -f docker/ros-noetic/docker-compose.gpu.yaml \
  up -d --no-build --force-recreate

# 컨테이너 안에서 GPU 전달 확인
nvidia-smi
python3 -c 'import torch; print(torch.cuda.is_available(), torch.cuda.get_device_name(0))'
```

컨테이너에는 CPU용 대신 CUDA용 PyTorch wheel을 설치한다. 예를 들어 Python 3.8 환경의 torch 2.4.1은 torchvision 0.19.1과 CUDA 12.1 wheel 조합을 사용한다. [PyTorch 설치표](https://pytorch.org/get-started/previous-versions/). WSL2에는 Linux NVIDIA 드라이버를 설치하지 않고 Windows 드라이버를 사용한다. [NVIDIA CUDA on WSL 안내](https://docs.nvidia.com/cuda/wsl-user-guide/)

### 현재 PC에서 재부팅 후 GCN GPU 실행

Windows에서 Docker Desktop을 켠 다음 WSL에서 실행한다. 기존 `vip3-parking-ros`에는 GPU 할당과 `/data/gcn310` Python 환경이 준비돼 있다. `docker start`는 이 환경을 보존한다. 아래는 기존 컨테이너를 시작하는 절차이며 이미지 재빌드는 필요 없다.

```bash
cd /home/jang/2026-2-VIP3
docker start vip3-parking-ros
docker exec -it vip3-parking-ros bash
cd /root/ws
./scripts/build_ws.sh -j2 -l2
source devel/setup.bash
./scripts/rosbridge.sh
```

위 터미널은 유지한다. MORAI에서 Network `config/morai/261110_VIP3_Network_26.R1.H3.json`, Sensor `config/morai/261110_VIP3_Sensor_26.R1.H3.json`을 Import하고 각각 Connect → Play한다. 이 센서셋은 4×1280×960이며 아래 기본 SVM 설정과 대응한다.

새 WSL 터미널 B:

```bash
docker exec -it vip3-parking-ros bash
cd /root/ws
source devel/setup.bash
roslaunch vip3_perception svm.launch
```

새 WSL 터미널 C:

```bash
docker exec -it vip3-parking-ros bash
cd /root/ws
source devel/setup.bash
roslaunch vip3_perception gcn_slot_detector_gpu.launch \
  repository:=/root/external/parking/gcn-parking-slot \
  checkpoint:=/root/external/parking/gcn-parking-slot/weights/checkpoint_epoch_200.pth \
  device:=cuda
```

이 launch는 `/data/gcn310/bin/python`을 사용하므로 별도 venv activate는 필요 없다. 새 WSL 터미널 D:

```bash
docker exec -it vip3-parking-ros \
  vip3-ros-gui rqt-image /perception/gcn/overlay/compressed
```

검사는 별도 컨테이너 터미널에서 수행한다. 첫 명령은 Ctrl+C로 끝낸 뒤 다음 명령을 실행한다.

```bash
rostopic hz /perception/svm/clean_bev/compressed
rostopic hz /perception/gcn/overlay/compressed
python3 tools/svm/measure_live_latency.py --duration 65 --cameras \
  --output /data/gcn-svm-latency.json
```

측정 파일은 새 경로를 사용한다. `camera_latest_source_skew_ms`는 최근 수신한 카메라 4장의 source timestamp 차이다. 수신 Hz가 정상이어도 이 차이가 크면 동기 SVM은 오래된 일치 프레임을 선택하거나 출력을 보류한다. source timestamp와 ROS wall time 차이를 실제 전송 지연으로 해석하지 않는다. [지연 수정과 측정 범위](system/svm-performance.md#2026-11-20-gcn-시간-검사와-svm-병목-수정)

종료할 때 각 실행 터미널에서 Ctrl+C를 누른 다음 WSL에서 `docker stop vip3-parking-ros`를 실행한다.

### rqt가 작업표시줄에만 뜨고 창이 보이지 않을 때

2026-11-20에는 ROS overlay가 약 9Hz로 정상 발행되고 rqt 구독도 연결됐으나 Windows에서 창이 보이지 않았다. 창 제목은 `[WARN:COPY MODE]`였고 `/mnt/wslg/weston.log`에 `rdp_allocate_shared_memory: Failed to open ... Input/output error`, `use_gfxredir = 0`이 기록됐다. WSLg 공유 메모리 화면 전달 실패였으며, 창 위치를 바꿔도 해결되지 않았다. [Microsoft WSLg 관련 이슈](https://github.com/microsoft/wslg/issues/1456)

먼저 WSL에서 마지막 렌더링 상태를 확인한다.

```bash
grep 'use_gfxredir' /mnt/wslg/weston.log | tail -n 1
```

위 증상과 `use_gfxredir = 0`이 함께 확인되면 아래 명령으로 WSLg 화면 서버만 재시작한다. 열린 Linux GUI 창은 닫히므로 다시 실행해야 한다. 이 복구는 WSL 전체 종료·컨테이너 재시작을 하지 않는다.

```bash
# WSL 터미널에서 실행
wsl.exe --system -u root -- sh -c 'kill -TERM "$(pidof weston)"'
```

화면 서버가 다시 뜬 뒤 확인·재실행한다.

```bash
grep 'use_gfxredir' /mnt/wslg/weston.log | tail -n 1
docker exec -it vip3-parking-ros \
  vip3-ros-gui rqt-image /perception/gcn/overlay/compressed
```

당시 `use_gfxredir = 1`로 복구됐고 사용자가 실제 영상 표시를 확인했다. SVM·GCN은 동일 PID로 유지됐다. 이 절차는 확인한 공유 메모리 오류에 대한 복구이며 모든 GUI 표시 문제의 공통 해결법은 아니다.

<a id="operations"></a>
## 7. 종료와 정적 점검

종료 순서는 제어·수집 → SVM·상태·뷰어 → bridge다. 각 실행 터미널에서 Ctrl+C로 끝내고 `exit`로 셸을 닫는다. 사용 중인 다른 프로젝트 컨테이너나 전체 ROS 프로세스를 일괄 종료하지 않는다.

```bash
# 호스트 저장소 루트, 이 프로젝트 컨테이너만
./scripts/docker_ros_up.sh stop       # 중지, 컨테이너 유지
# 다시 사용
./scripts/docker_ros_up.sh up
# 컨테이너 자체가 필요 없을 때만 (이름 지정된 build/devel 볼륨은 유지)
./scripts/docker_ros_up.sh down
```

정본 설정·실행 배선 변경 후 아래를 확인한다. 호스트에 PyYAML 등 검사 의존성이 없으면 컨테이너에서 실행한다.

```bash
python3 tools/check_sensor_preset.py
python3 tools/check_topic_contract.py
python3 tools/check_node_imports.py
python3 tools/check_launch_params.py
python3 scripts/verify_morai_topics.py --list  # ROS master 없이 계약만 확인
```

<a id="contributing"></a>
## 8. 팀원이 명령을 추가하는 양식

해당 파트 절에 아래 내용을 채우고, 입력 bag/설정 버전과 함께 검증한다. 여러 대안은 동시 실행인지 하나만 선택하는지 표시한다. 새 패키지가 없는데 예정 launch를 만들어 넣지 않는다.

```text
기능 / 담당:
확인 날짜 / 코드 커밋:
실행 위치: 호스트 저장소 루트 | 컨테이너 /root/ws | 별도 환경
선행 조건: bridge, 입력 토픽, 모델/데이터/보정 파일
실행 명령:
정상 출력: 토픽·화면·파일·서비스 응답
종료 방법:
확인한 조건 / 남은 제약:
```

실행법은 이 문서에 유지하고, 각 작업의 결과·실패·다음 할 일은 [팀 작업 노트](notes/README.md)에 남긴다.
