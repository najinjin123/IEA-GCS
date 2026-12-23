# IEA GCS 0.5.0  ·  ArduCopter SITL

노트북에서 WSL의 가상 쿼드콥터를 조종하고 비행 경로와 계측값을 기록해. 이 프로그램의 키보드 비행 기능은 로컬 ArduCopter SITL 전용이야. 실기체 FC나 ELRS를 연결할 필요 없어.

## IEA Quad X 적용과 확인

**Start-IEA.cmd**를 실행하면 새 SITL 세션에 IEA 기체 모델을 적용해. 이전 세션을 유지한 상태에서 다시 실행하면 기존 기체에 연결돼. 가상 기체를 착륙시키고 시동 해제를 확인한 뒤 필요한 기록을 저장해. 기존 SITL 터미널에서 Ctrl+C를 누르고 GCS를 닫은 다음 통합 실행기를 한 번만 실행해.

GCS 메인 창에서 **4 → 연결 설정**을 열어. 시동이 꺼진 상태에서 로컬 SITL이 확인되면 MAVLink로 14개 설정을 읽어 목표값과 비교해. **사양 일치 14 / 14**는 이번 연결에서 14개 값이 모두 일치했다는 뜻이야. 숫자가 다르면 주황색으로 표시해. 일부 구버전은 SIM_FRM 항목을 제공하지 않아. 응답이 없는 항목은 — 로 남겨 두고 일치 판정을 보류해. 이 화면에서는 설정을 읽기만 해.

| 항목 | 모델에 적용한 값 | 근거 |
|---|---|---|
| 배터리 포함 이륙 중량 | 1.000 kg | 시뮬레이션 목표 중량 |
| 대칭 Quad X | 모터 간 대각선 400 mm | 설계 확정 전 임시값 |
| 모터 | SunnySky X2216 III 880KV 4개 | 구입 사양, 제조사 시험표로 호버 동작 근사 |
| 프로펠러 | 지름 10인치, 원판 면적 합계 0.202683 m² | 피치는 APC 10×4.7로 가정 |
| HRB 4S LiPo | 공칭 14.8 V, 시작 16.8 V, 4,000 mAh | 모델에는 4 Ah, FC에는 4,000 mAh로 입력 |

1 kg을 4개 모터가 고르게 지탱하면 모터당 250 gf가 필요해. SunnySky의 14.8 V 정지 추력 시험에서 200 gf의 1.3 A와 300 gf의 2.3 A 사이를 선형 보간했어. 모터당 약 1.8 A, 합계 약 7.2 A와 106.56 W를 호버 기준으로 썼어. 실제 전류는 전압과 부하 등에 따라 달라져. 전자장치 소비 전력과 배터리 실측 특성은 포함하지 않았어.

SITL은 모터 KV를 직접 입력받지 않아. 전압의 제곱에 비례하는 정지 추력 근사와 시험표의 단시간 최대 추력 1,650 gf를 이용해 완충 상태의 호버 추력 비율을 (250 / 1,650) × (14.8 / 16.8)² ≈ 0.1176으로 잡았어. 이 값은 시뮬레이터 내부의 추력 비율이야. 조종기 스로틀이나 실제 FC의 MOT_THST_HOVER 값으로 사용하면 안 돼.

항력, 배터리 내부 저항, 관성 등 미측정 항목은 ArduPilot의 기본 모델과 자동 계산을 사용해. PID, 안전 검사, 실기체 설정, ELRS 설정은 변경하지 않아. 이 모델로 실기체 비행시간이나 안정성을 보증할 수 없어.

실행기는 `sitl/iea-x.json`과 `sitl/iea.parm`을 검사하고 WSL의 `~/.local/state/iea-gcs/quad-x-<설정별 식별값>` 안에서 SITL을 실행해. 기존 시뮬레이터와 별도로 설정과 로그를 저장하고, 같은 사양으로 재시작하면 해당 폴더를 다시 사용해. 기존 EEPROM을 지우지 않아. **IEA-GCS.pyw**만 열면 GCS만 실행돼.

## 인하대학교 시작 위치

**Start-IEA.cmd**가 새로 시작하는 ArduCopter SITL의 출발점은 인하대학교 인천캠퍼스 대표 좌표(북위 37.44941°, 동경 126.65343°)야. 시뮬레이션의 초기 해발 고도는 20 m로 정했고, 기수는 북쪽(0°)을 향해. 고도는 가상 설정값이야. 이륙 버튼의 3 m는 홈 기준 상대 고도야.

비행 화면과 비행 경로 화면 상단의 좌표는 MAVLink로 들어온 현재 위치야. GPS가 갱신되기 전에는 수신 대기로 표시해. 시작점에서 450 m 이내면 인하대학교, 그 밖은 다른 위치로 표시해. 450 m는 화면 표시 기준이야. 비행 경로나 허용 범위를 제한하지 않아.

기존 SITL이 실행 중이면 시작 위치를 그대로 유지해. 이전 위치에서 시작한 세션은 먼저 가상 기체가 지상에 있고 시동이 꺼졌는지 확인하고 필요한 기록을 저장해. 기존 시뮬레이터의 터미널에서 Ctrl+C로 종료하고 GCS를 닫은 뒤 **Start-IEA.cmd**를 실행해. 지도에서 기체를 찾기 어려우면 MAVProxy에서 기체 추적을 켜거나 지도를 축소해.

## 바로 시작하기

ZIP을 새 폴더에 전부 풀어. 기존 프로젝트에 덮어쓸 필요 없어. Windows용 Python 3.13 x64가 필요해. 패키지가 없으면 첫 실행 때 설치 여부를 물어봐. 동의하면 실행 파일 옆 전용 폴더에 PySide6-Essentials와 pymavlink를 설치해.

| 현재 상태 | 실행할 파일 |
|---|---|
| 전에 설치한 WSL Ubuntu 24.04의 SITL과 GCS를 함께 시작 | **Start-IEA.cmd** |
| SITL은 이미 실행 중이고 GCS만 새로 시작 | **IEA-GCS.cmd** |

GCS 창은 한 개만 열어 둬. 이전 버전이 실행 중이면 그쪽에서 먼저 착륙과 시동 해제를 확인해. 필요한 기록을 CSV로 저장하고 이전 GCS를 닫은 뒤 새 폴더에서 실행해. 함께 시작한 터미널은 비행 중에 계속 열어 둬.

### 첫 비행

1. **TCP 연결됨**이 뜨면 **F5**를 눌러. **SITL 확인됨**과 지상 상태가 표시될 때까지 기다려.
2. **GUIDED 전환**을 누르고 **GUIDED / DISARMED**가 뜨면 **시동**을 눌러. 5초 안에 **시동 확인**을 한 번 더 눌러. 이미 GUIDED라면 모드 전환은 건너뛰어.
3. **GUIDED / ARMED**가 뜨면 바로 **이륙 · 3 m**를 눌러. 목표 고도 근처에서 안정된 뒤 **키보드 준비**가 나타나.
4. 제어 창을 열어 둔 채 숫자 **2**를 눌러 이동 경로를 봐. W를 2~3초 누르고 놓아 봐. 지도에서 위쪽은 북쪽이고, W의 전진 방향은 기수가 가리키는 쪽이야. 제자리 회전과 고도 변화는 수평 궤적을 거의 바꾸지 않아.
5. 마치려면 **착륙 · LAND**를 눌러. **지상**과 **LAND / DISARMED**를 모두 확인해. 제어 창을 닫거나 Space를 눌러도 자동 착륙하지 않아.
6. 필요하면 종료, 데이터 소스 변경, 기록 초기화 전에 **CSV 저장**을 눌러 줘. 최근 최대 18,000개 샘플을 저장해. 수신하지 못한 값은 빈칸으로 남겨.

### 키보드 비행

| 키 | 기체 기준 동작 | 목표 속도 |
|---|---|---|
| W / S | 전진 / 후진 | 1 m/s |
| A / D | 왼쪽 / 오른쪽 이동 | 1 m/s |
| ↑ / ↓ | 상승 / 하강 | 0.5 m/s |
| ← / → | 기수 왼쪽 / 오른쪽 회전 | 30°/s |
| Space | 이동과 회전 입력 취소 | 0 |

- **W + D**는 오른쪽 대각선 전진이야. 대각선에서도 총 수평 목표 속도는 1 m/s야. 이동하면서 상승과 회전도 동시에 할 수 있어.
- 마지막 키를 놓거나 GCS에서 다른 창으로 전환하면 유효한 조종 연결에서 정지 명령을 보내. 감속에는 시간이 걸려. Space를 누르는 동안에는 새 이동 입력을 무시해. 손을 뗀 뒤 다시 키를 눌러.
- 홈 기준 고도 1 m 이하에서는 키보드 하강 명령을 차단해. 실제 고도는 관성 때문에 더 낮아질 수 있어. 지면까지 내려가려면 LAND를 사용해.
- 키보드 제어는 F5 창이 열린 상태에서 제어 창이나 GCS의 1~3번 화면을 선택했을 때 동작해. 설정 화면이나 다른 프로그램에서 돌아오면 키를 다시 눌러.
- 잠금이 풀리지 않으면 TCP 5762와 SITL 확인 표시, GUIDED / ARMED, 비행 중 상태, 최신 고도 수신 여부를 확인해. 가상 기체의 경고가 뜨면 내용을 먼저 확인해. 통신이 끊기면 현재 입력을 지우고 재연결 후 이전 이동을 재개하지 않아. 연결이 끊어진 동안에는 정지 명령도 전달되지 않아.

### 다음에 SITL을 다시 켤 때

평소에는 **Start-IEA.cmd**를 사용해. 직접 실행하려면 Ubuntu 터미널에서 압축을 푼 IEA-GCS 폴더로 이동한 후 아래 명령을 실행해. 기존 SITL이 실행 중이면 새로 시작하지 마.

```bash
source ~/venv-ardupilot/bin/activate &&
simdir=$(python3 -B ./sitl/stage.py) &&
cd ~/ardupilot/ArduCopter &&
../Tools/autotest/sim_vehicle.py -v ArduCopter -f X --model X:iea-x.json \
  --use-dir="$simdir" --add-param-file="$simdir/iea.parm" \
  --custom-location=37.44941,126.65343,20,0 --map --console
```

MAVProxy는 기존 TCP 5760을 계속 사용해. IEA GCS는 로컬 TCP 127.0.0.1:5762로 직접 연결해. MAVProxy에 output add를 다시 입력할 필요 없어. 통합 실행기는 설치된 SITL을 시작해. GCS 단독 실행기는 관제 프로그램만 열어.

### 연결이 안 될 때

- **연결 설정 → ArduCopter SITL · 자동 연결**을 선택해. Ubuntu의 ArduCopter 창에서 SERIAL1과 TCP 5762가 표시되는지 확인해. 같은 포트를 쓰는 다른 GCS 창이 열려 있으면 중복 실행을 정리해. 이 앱은 TCP 연결이 끊어지면 자동으로 다시 시도해.
- **DEMO**가 보이면 내장 가상 FC를 보고 있는 거야. SITL 상태를 보려면 위의 자동 연결 항목으로 돌아가면 돼.
- UDP 옵션은 별도의 MAVProxy 출력을 시험할 때만 사용해. WSL 주소 172.28.64.1은 이 PC에서 확인한 값이라 재시작 후 바뀔 수 있어. 이 PC에서는 UDP 18550 수신이 확인되지 않아 TCP를 기본으로 설정했어. 방화벽이나 Windows 앱 제어 설정은 바꿀 필요 없어.

## 화면 읽기

| 화면 | 확인할 내용 |
|---|---|
| 1 · 비행 화면 | 기체 자세, 상대 고도, 속도, 배터리, 출력 채널, 비행 모드 |
| 2 · 비행 경로 | 로컬 원점에서 동쪽과 북쪽으로 이동한 거리(m) |
| 3 · 텔레메트리 | 시간에 따른 계측값과 수신 상태 |
| 4 · 연결 설정 | 데이터 소스 선택, 수신 메시지 수와 오류, 가상 기체 설정 |

SITL에서 배터리 전압과 출력은 시뮬레이터가 보고한 값이야. 프로젝트에서 사용할 4S 배터리의 측정값으로 해석하면 안 돼. CH1~CH4는 출력 펄스 폭(μs)이야. 해당 값만으로 모터 회전수나 추력을 알 수 없어.

## 내장 가상 FC로 키보드 연습하기

연결 설정에서 **가상 FC · 키보드 연습**을 선택해. 아래 표는 DEMO용이야. SITL에서는 위의 키보드 비행 표를 따라 줘. 내장 모델과 ArduCopter SITL은 서로 독립적으로 동작해.

| 키 | 동작 |
|---|---|
| W / S | 전진 / 후진 |
| A / D | 좌측 / 우측 |
| ← / → 또는 Q / E | 기수 반시계 / 시계 회전 |
| ↑ / ↓ | 상승 / 하강 |
| Space | 가상 비행 일시정지 / 재개 |
| R | 기체 시점 변경 |
| 1 ~ 4 | 비행 화면, 경로, 텔레메트리, 설정 |
| Esc | 비행 화면으로 복귀 |

W를 누르면 피치가 음수, D를 누르면 롤이 양수가 돼. 통신 끊기를 누르면 가상 FC는 0.3초 후에 입력을 중립으로 되돌리고, GCS는 마지막 하트비트 이후 1.6초가 지나면 연결 끊김으로 표시해. 통신 복구를 누르면 다시 수신해. 게임패드 우선 옵션은 Windows XInput 1번 장치를 사용해.

## 통신과 데이터 처리

TCP에서 ArduPilot 쿼드콥터의 유효한 HEARTBEAT를 받으면 MAV_CMD_SET_MESSAGE_INTERVAL로 아래 6종의 메시지 전송 주기를 요청해. 실제 수신율은 달라질 수 있어. UDP는 수신만 해.

| MAVLink 메시지 | 요청 주파수 | 화면 처리 |
|---|---:|---|
| ATTITUDE | 20 Hz | 롤·피치·요를 rad에서 °로 변환 |
| LOCAL_POSITION_NED | 10 Hz | x 북쪽, y 동쪽, z 아래쪽. 고도는 −z, 상승 속도는 −vz |
| GLOBAL_POSITION_INT | 5 Hz | 로컬 위치가 끊기면 홈 기준 상대 고도와 속도 사용 |
| SYS_STATUS | 2 Hz | 배터리 전압, 전류, 잔량 |
| BATTERY_STATUS | 2 Hz | 배터리 ID 0의 유효 전압 합, 전류, 잔량 |
| SERVO_OUTPUT_RAW | 5 Hz | 포트 0의 출력 채널 1~4를 μs로 표시 |

제어 창은 추가로 SIMSTATE와 EXTENDED_SYS_STATE를 요청하고 SIM_SPEEDUP 값을 읽어. 127.0.0.1의 TCP 5762에서 기체·장치 ID 1/1인 ArduCopter 쿼드의 시뮬레이터 표시가 확인돼야 제어가 가능해. 조종 입력은 SET_POSITION_TARGET_LOCAL_NED로 기체 기준 속도와 회전율을 전송해. 이 검사는 우발적 연결을 줄이기 위한 장치야. 실기체 데이터를 같은 포트에 전달하지 마.

유효한 하트비트로 기체와 장치 ID를 고정해. 외부 연결에서 하트비트가 3.2초 넘게 끊기면 연결 끊김으로 표시해. 자세와 위치 등은 1.5초, 배터리는 5초 이상 갱신되지 않으면 숨겨.

## 소스 실행 및 테스트

src 폴더에서 start.cmd로 소스를 직접 실행할 수 있어. 아래 명령은 ZIP을 푼 뒤 IEA-GCS.cmd가 있는 폴더에서 PowerShell로 실행해. 테스트 중에는 로컬 UDP 18550을 비워 둬.

```powershell
cd src
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe bundle.py ..\IEA-GCS.pyw
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
```

- 실측 질량과 프레임 치수가 확정되면 src/airframe.py의 IEA_MASS_KG와 IEA_DIAGONAL_M을 수정하고 위의 bundle.py와 테스트를 다시 실행해. 모델 파일과 GCS의 목표값이 같이 바뀌어. 테스트의 설계 기준과 이 문서의 수치도 새 사양과 대조해.
- app.py와 drawing.py가 화면과 입력을 처리해.
- station.py가 TCP 연결과 재접속, UDP 수신, MAVLink 데이터 해석과 기록을 처리해.
- sitl_control.py가 SITL 확인, 이착륙, 키보드 제어와 정지 처리를 담당해.
- tests/test_keyboard.py는 가상 통신 상대와 Qt 키 이벤트로 조작과 연결 단절을 확인해.
- flight.py가 내장 가상 FC와 MAVLink 인코딩을 담당해.
- tests/test_vector.py에서 통신, 기록, 화면을 검사해. 실제 무선 구간과 실기체 비행은 검증 범위에 포함되지 않아.

## 참고 문서

- [인하대학교 인천캠퍼스 좌표](https://mapcarta.com/W472447787)
- [ArduPilot 시뮬레이터 시작 옵션](https://github.com/ArduPilot/ardupilot/blob/master/Tools/autotest/sim_vehicle.py)
- [SunnySky X2216 III 880KV 시험표](https://en.rcsunnysky.com/x-fixedwingseries/44.html)
- [ArduPilot 기체 모델](https://github.com/ArduPilot/ardupilot/blob/master/libraries/SITL/SIM_Frame.cpp)
- [ArduPilot 모터 모델](https://github.com/ArduPilot/ardupilot/blob/master/libraries/SITL/SIM_Motor.cpp)
- [ArduCopter GUIDED 명령](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html)
- [ArduPilot SITL과 GCS 연결](https://ardupilot.org/dev/docs/using-sitl-for-ardupilot-testing.html)
- [MAVLink 메시지 전송 주기 요청](https://ardupilot.org/dev/docs/mavlink-requesting-data.html)
- [MAVLink 공통 메시지 정의](https://mavlink.io/en/messages/common.html)
