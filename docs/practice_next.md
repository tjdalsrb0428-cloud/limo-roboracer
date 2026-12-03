# 다음 실습 절차서 (2시간, LIMO Pro 기준 · 2026-12-03 갱신)

목표: **dev 버전 실차 검증** — lite 켬/끔 비교, 범퍼 쪽 라이다 마스크, 장애물 반응, 후진 탈출, 줄자 측정.
원칙: 로봇 호스트 파일은 수정하지 않는다(우리 파일은 `~/Documents` 안에만). 주행·기록 중 대용량 작업(docker pull, 큰 복사) 금지.
명령은 ROS2 버전(`limo_race`) 기준. python3 버전은 `docs/ros2_commands.md` 첫머리 참고.

| 시간 | 단계 |
|---|---|
| 0~5분 | 1. 하드웨어 확인 |
| 5~15분 | 2. 핫스팟·SSH |
| 15~20분 | 3. 드라이버 |
| 20~45분 | 4. 코드·컨테이너(docker pull이 대부분) |
| 45~55분 | 5. 점검(센서·TF 지연·자기 몸체 점·줄자) |
| 55~70분 | 6. 매핑 → 레이스라인 |
| 70~105분 | 7. 주행 시험(lite 켬/끔, 장애물, 후진) |
| 105~120분 | 8. 결과 저장, 9. 정리 |

---

## 0. 전날 준비 (노트북)
- [ ] dev 최신이 GitHub에 있는지: `cd /home/mksung0428/Downloads/LIMO_GAZEBO/ws_limo_humble && git status && git log origin/dev -1 --oneline`
- [ ] USB 메모리에 이미지 백업: `cp /home/mksung0428/limo-robot_v2.tar /media/mksung0428/USB이름/` (pull이 멈추거나 느릴 때 대비, v2 약 0.35 GB 예상)
- [ ] 줄자, 노트북 충전기, USB Wi-Fi 동글, 폰 충전(핫스팟), 가는 기둥 역할 물건(의자 등은 현장)

## 1. 하드웨어 확인 (5분)
- [ ] 바닥에 놓기, 로봇 번호 기록: ______
- [ ] 바퀴 노브 = Ackermann, 전원 버튼 **살살 길게**, 앞 LED 녹색
- [ ] 조종기 SWB **가운데**(수동)로 전후진·조향 살짝 확인
- [ ] 배터리 전압은 5단계 check_sensors에서 확인(12-02 11.3 V)

## 2. 핫스팟·SSH (10분) — 학교 Wi-Fi는 로봇이 자주 끊김 → **핫스팟부터**
1. 폰 핫스팟 켜기 → 로봇 화면에서 핫스팟 연결 → 로봇 터미널 `hostname -I` → 172.20.10.x 기록: ______
2. 노트북도 같은 핫스팟 → 노트북 터미널(`mksung0428@`):
```bash
ping -c 3 172.20.10.로봇
ssh -o ServerAliveInterval=5 wego@172.20.10.로봇
```
   - 비번 `wego`, 메뉴가 나오면 `1`. 호스트 키 경고(`known by other names`)는 같은 로봇이면 `yes`.
   - 이후 "로봇 창"은 전부 이 방식으로 새 노트북 터미널에서 ssh 해서 연다.

## 3. 드라이버 (5분) — 로봇 창 1 (계속 켜 둠)
조교 `wego teleop_launch.py`가 범용 드라이버를 띄우면 Ackermann에서 /odom이 안 나온다(12-02, "Invalid motion mode"가 계속 나옴).
→ Ackermann 전용 드라이버를 띄우는 우리 launch를 쓴다. 코드는 4단계에서 받으므로 **4단계 clone 후에** 실행:
```bash
export ROS_LOCALHOST_ONLY=1; source /opt/ros/humble/setup.bash; source ~/wego_ws/install/setup.bash
ros2 launch ~/Documents/limo-roboracer/scripts/real/pro_driver.launch.py
```
- 정상: "Invalid motion mode"는 시작 직후 몇 줄만, `Now lidar is scanning...`.
- docker pull 중 `Check sum failed` 몇 줄은 무해. 계속 쏟아지거나 라이다 `Failed`면 Ctrl+C 후 다시 실행.
- 혹시 조교 launch가 원래대로(`limo_ackerman_base`)면 `ros2 launch wego teleop_launch.py`도 된다(확인: `pgrep -af limo_ackerman_base`).

## 4. 코드·컨테이너 (25분, 대부분 docker pull) — 로봇 창 2
**dev 브랜치**를 받는다(성공 버전 main으로 돌아가려면 아래 `-b dev`를 빼고 다시 clone).
```bash
rm -rf ~/Documents/limo-roboracer
git clone -b dev --depth 1 --filter=blob:none --sparse https://github.com/tjdalsrb0428-cloud/limo-roboracer.git ~/Documents/limo-roboracer
cd ~/Documents/limo-roboracer && git sparse-checkout set scripts config docker docs src/limo_race src/limo_race_msgs
bash scripts/real/setup.sh limo_pro
```
- clone이 끝나면 바로 로봇 창 1에서 3단계 드라이버 실행.
- pull 진행 표시가 몇 분째 그대로면 다른 창에서 `uptime` → 부하가 0.x면 멈춘 것 → Ctrl+C 후 `bash scripts/real/setup.sh limo_pro` 다시(받은 부분은 이어짐).
  또 멈추면 USB: `bash scripts/real/setup.sh limo_pro --tar /media/wego/USB이름/limo-robot_v2.tar`
- 끝 줄 `limo_race 빌드` → `Finished` 확인. 안내 문구의 `teleop_launch.py`는 무시(3단계 사용).
- 컨테이너 들어가기(로봇 창 2, 3, 4 공통): `sudo docker exec -it limo_race bash` → 프롬프트 `(limo_race)`.

## 5. 점검 (10분) — 로봇 창 2 `(limo_race)`, 로봇 정지
```bash
ros2 run limo_race check_sensors --ros-args -p robot:=limo_pro
timeout 3 ros2 run tf2_ros tf2_echo odom base_link
python3 scripts/real/check_scan_tf.py --sec 10
```
- check_sensors: /scan 10, /odom 50, /odometry/filtered 30, /imu 100 Hz, motion_mode 1. 배터리 V 기록: ____
- tf2_echo: 값이 찍히면 EKF가 TF 발행 중 → `own_odom` 쓰지 않음(기본값 그대로).
- **check_scan_tf**(장애물 반응 지연 진단): "스캔 시각 TF 찾음 __ %", "스캔 stamp − 최신 TF __ ms" 기록. (dev는 0.1 s 이내 최신 TF로 대신 씀)
- **줄자**(범퍼 포함 차체 모델, 지금 값은 추정): 차 길이(범퍼 제외) ____ cm (프로파일 32.2), 바퀴 바깥 폭 ____ cm (22.0),
  범퍼가 차 앞 끝보다 나온 길이 ____ cm (7), 범퍼 폭 ____ cm, 라이다 중심 ~ 차 앞 끝 ____ cm (프로파일 5.8 = 16.1−10.3).

## 6. 매핑 → 레이스라인 (15분)
로봇 창 2: 조종기 SWB **가운데**(수동)
```bash
ros2 launch limo_race mapping.launch.py robot:=limo_pro map:=t1210
```
- 0.3~0.5 m/s로 한 바퀴 → **섬(덕트) 옆 직선 구간 가운데**에서 출발과 같은 방향으로 세움(끝을 섬 끝 옆에서 멈추면 레이스라인 루프 추출 실패).
로봇 창 3: `sudo docker exec -it limo_race bash` →
```bash
ros2 service call /map_saver/save std_srvs/srv/Trigger
```
- 창 2에 `루프 ICP: 인라이어 0.5↑, 평균 오차 5 cm↓` + `저장:` 줄 → 창 2 Ctrl+C. `ICP 신뢰 낮음`/`출발점에서 멀다`면 출발점 근처로 가서 다시 저장.
로봇 창 2:
```bash
ros2 launch limo_race raceline.launch.py map:=t1210
```
- `레이스라인: 길이 __ m, 최대곡률 __ (한도 1.25), 최소벽거리 __ m` 기록 → `저장:` 줄 뒤 Ctrl+C(그 뒤 "발행 중"은 대기 상태라 정상).
- 지도 그림 확인: 로봇 화면에서 `~/Documents/limo-roboracer/maps/real/t1210_raceline.png`(빨간 선 = 레이스라인).

## 7. 주행 시험 (35분)
준비: 차를 매핑 끝 자세(출발 위치·방향)에 놓기, 조종기 SWB **위**(코드 제어), 한 명은 조종기 들고 대기.
**정지 방법: Ctrl+C로 안 꺼진다(12-02).** → 조종기 SWB **가운데** + 로봇 창 3에서 `pkill -f "limo_race/lib"`.
매 시험 사이에 남은 프로세스 확인: `pgrep -af "limo_race/lib"` → 있으면 위 pkill.

로봇 창 2(주행) / 로봇 창 3(출발·정지):
```bash
# 창 2
ros2 launch limo_race race.launch.py robot:=limo_pro map:=t1210 vmax:=0.5
# 창 2에 READY 뒤, 창 3
ros2 run limo_race go
```
- 시작 로그에 `[lite] 정거장 12개`, `[차체] {... 'r': 0.1215 ...}`가 나오면 dev + lite 켬.

| # | 시험 | 명령 차이 | 기록 |
|---|---|---|---|
| 7-1 | 정지 상태 자기 몸체 점 | READY 후 go 하지 말고 창 3: `timeout 5 ros2 topic echo /race/plan --field n_obstacle` | 숫자가 0 근처여야 함(주변 1~2 m 비우고). 크면 범퍼 마스크 문제 → 숫자 기록 |
| 7-2 | lite 켬, 장애물 없음 | `vmax:=0.5` → 되면 `vmax:=1.0`, 3바퀴 | `LAP`, `plan=`(ms), `obs=`, `o=`(치우침), 벽 접촉 |
| 7-3 | lite 끔, 장애물 없음 | `vmax:=1.0 lite:=false`, 3바퀴 | 같은 항목 → 7-2와 비교 |
| 7-4 | 장애물 회피(lite 켬) | `vmax:=1.0`, 박스 1~2개 + 가는 다리(의자) | 충돌 여부, 피하기 시작한 거리(영상), `obs=` |
| 7-5 | 사람 끼어들기 | 주행 중 2 m 앞에 사람이 들어섬 | 반응까지 걸린 시간(영상), 로그 `회피 방향 결정` |
| 7-6 | 후진 탈출 | `vmax:=0.3`, 통로를 상자로 완전히 막기 | `정지 감지 -> 후진`, `Hybrid A*` 로그, 실제로 후진하는지 |

- lite 결정 기준: 7-2와 7-3이 둘 다 무충돌이면 plan이 짧은 쪽(시뮬에선 lite 켬). 한쪽이라도 접촉·탈출이 생기면 그쪽 버림.
- 영상은 폰으로(소리 불필요). 시험 번호를 말하거나 화면에 보여 주고 시작하면 나중에 분석하기 쉽다.

## 8. 결과 저장 (5분)
- 숫자는 SSH 화면에서 복사해 노트북 메모로. 지도 파일은 핫스팟 scp가 멈추므로 **USB 메모리**로:
```bash
# 로봇 창(호스트, 컨테이너 밖). USB 꽂은 뒤 경로 확인: ls /media/wego/
cp ~/Documents/limo-roboracer/maps/real/t1210* /media/wego/USB이름/
```

## 9. 정리 (10분) — 반드시
1. 로봇 창 3: `pkill -f "limo_race/lib"`, 로봇 창 1(드라이버): Ctrl+C
2. 컨테이너 밖 로봇 창에서:
```bash
bash ~/Documents/limo-roboracer/scripts/real/teardown.sh
rm -rf ~/Documents/drv
```
   - 오늘 로봇에 새로 저장한 Wi-Fi가 있으면 `sudo nmcli con delete 이름` (핫스팟 이름은 `nmcli con show`로 확인)
3. `sudo shutdown now`, 불 꺼짐 확인, 번호 맞춰 반납.

---

## 문제 대처
| 증상 | 원인·대처 |
|---|---|
| "Invalid motion mode"가 계속 나옴 | 조교 launch가 범용 드라이버 → 3단계 `pro_driver.launch.py`. Ackermann 모드는 정상 |
| 학교 Wi-Fi에서 로봇만 ping 안 됨 | 로봇 Wi-Fi 끊김(12-02) → 핫스팟 |
| 붙여넣기·키 입력이 늦음 | 네트워크 지연. 멈추면 엔터 → `~` `.` 로 SSH 끊고 재접속 |
| SSH 창을 닫았는데 차가 계속 감 | 컨테이너 안 프로그램은 살아 있음 → SWB 가운데 + `pkill -f "limo_race/lib"` |
| docker pull이 멈춤(부하 0) | Ctrl+C 후 setup.sh 다시, 또 멈추면 `--tar USB` |
| `Package 'limo_race' not found` | 코드 폴더에서 `source install/setup.bash`, 없으면 setup.sh 다시 |
| READY 안 뜸 | localizer 점수(0.8↑) 확인, `tf2_echo odom base_link` 확인(드라이버 켜져 있는지) |
| 차가 이상한 방향으로 감 / 손으로 옮김 | 정지 → 차를 출발 위치에 놓고 race.launch 다시(localizer 재초기화) |
| 로봇이 명령에 안 움직임 | SWB 위인지, check_sensors의 control_mode·motion_mode |
| `scp`가 0 %에서 멈춤 | 핫스팟 전송 느림 → USB 메모리 |
| `scp`에 `unknown user 1000` | 컨테이너에서 친 것 → 노트북 터미널에서 |
| v2 이미지에서 무언가 빠졌다는 오류(ModuleNotFoundError 등) | 예전 이미지로: `bash scripts/real/setup.sh limo_pro --image tjdalsrb0428/limo-robot:v1` |
