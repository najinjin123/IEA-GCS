# IEA GCS 0.7.1  ·  GPS 지도, USB FC 모니터와 ArduCopter SITL

**Connect-FC.cmd**는 Windows USB 모니터를 열어. **Start-IEA.cmd**는 WSL의 가상 쿼드콥터와 관제 화면을 함께 실행해. 실물 FC는 계측과 기록만 지원해. 실물 모드에서는 F5, 키보드 조종, 시동·이착륙 명령, 파라미터 변경이 모두 잠겨 있어.

## 비행 화면에서 GPS 지도 보기

1. **Start-IEA.cmd**로 SITL과 GCS를 시작하고 **1 · 비행 화면**을 열어. 기체 자세 옆에 현재 위치가 표시돼. SITL이 없으면 **Connect-FC.cmd → FC 없이 모의 수신 → 1**로 확인해. 모의 GPS는 인하대 기준점에서 출발해 반지름 18 m인 원을 그려. 한 바퀴에 약 42초가 걸려.
2. 지도 위쪽은 북쪽이야. 화면 중앙의 화살표는 기체가 바라보는 방향을 나타내. 방향을 알 수 없으면 원으로 표시해. 주황색 점은 처음 받은 위치이고 민트색 선은 최근 이동 경로야. 첫 위치는 자동 복귀 지점과 다를 수 있어.
3. **− / +** 또는 지도 위에서 마우스 휠로 축척을 바꿔. **크게**를 누르면 지도가 자세 영역까지 넓어져. **나란히**로 돌아오면 자세와 지도를 함께 볼 수 있어. **2 · 비행 경로**에서는 로컬 좌표계의 동·북 방향 이동 거리를 확인해.

### 위치 정보와 온라인 배경

- 지도는 FC가 보낸 MAVLink `GLOBAL_POSITION_INT`의 위·경도를 사용해. USB에서는 `GPS_RAW_INT`로 2D 이상 위치가 확인돼야 표시해. SITL에서 GPS 상태 메시지가 없을 때는 FC 추정 위치로 표시해. 내장 가상 FC만 인하대 기준으로 로컬 좌표를 변환해.
- 위치가 1.5초 넘게 갱신되지 않거나 GPS 위치 확정이 풀리거나 통신이 끊기면 현재 위치 표시를 숨겨. 다시 수신하면 중간 구간은 끊어서 그려. 지도는 최근 2,400개 지점과 구간 구분을 기억해. 기록 초기화나 소스 변경 시 궤적을 지워.
- 확인된 로컬 SITL, 내장 가상 FC와 모의 수신에서는 온라인 배경을 자동으로 불러와. **실물 USB와 UDP는 기본적으로 좌표 격자**가 보여. **지도 켜기**를 누르면 도로와 건물을 볼 수 있어. **배경 끄기**로 다시 격자만 표시할 수 있어. 인터넷 연결이 없어도 기체 표시와 경로는 계속 갱신돼.
- 온라인 배경을 켜면 화면에 보이는 지역의 지도 타일 번호와 접속 IP가 OpenStreetMap 서버에 전달돼. 타일 번호로 대략적인 위치를 알 수 있어. 받은 지도는 PC에 최대 64 MB까지 HTTP 캐시로 저장해. 지도 데이터 © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright). 지도는 위치 확인용이며 비행 가능 구역이나 장애물 정보를 보장하지 않아.

## 실물 FC를 USB로 확인하기

### FC가 도착하기 전

1. ZIP 전체를 풀고 **Connect-FC.cmd**를 실행해. WSL이나 SITL은 필요 없어. 기존 GCS에서는 **4 → 실물 FC 연결**로 들어갈 수 있어. 소스를 바꾸기 전에 필요한 기록은 CSV로 저장해.
2. **FC 없이 모의 수신**을 선택하고 숫자 **1**을 눌러. 기울기, 전압과 출력 채널이 보이면 화면과 MAVLink 해석 기능이 작동하는 거야. 이때 표시되는 기체 ID 42, 전압 15.84 V 등은 프로그램이 만든 예시야. 실제 COM 포트를 열지 않아.
3. 숫자 **3**으로 계기 그래프를 보고 **CSV 저장**으로 기록을 확인해. 모의 데이터는 화면과 CSV의 source 열에 **TEST**라고 표시돼. 오른쪽 위에서 **모의 수신 종료**를 누르면 돼.

### FC가 도착하면

1. **프로펠러를 모두 분리하고 비행 배터리를 분리해 둬.** 보드 설명서에서 USB 전원으로 FC를 구동할 수 있는지 확인해. MAVLink를 출력하는 펌웨어가 필요해. 펌웨어 설치나 교체는 GCS가 자동으로 하지 않아.
2. 같은 포트를 사용 중인 프로그램을 닫아. 데이터 전송이 가능한 USB 케이블로 FC와 노트북을 직접 연결해. **다시 검색**을 눌러 새로 나타난 COM 포트를 선택해. 포트가 하나면 미리 선택되지만 **USB 연결**을 누를 때까지 포트를 열지 않아.
3. 통신 속도는 기본 **115200 baud**로 시작해. 보드 설정이 다르면 해당 값을 사용해. 포트가 열리면 **수신 대기**, FC의 유효한 MAVLink HEARTBEAT가 들어오면 **USB 연결됨**이 표시돼. 포트를 열어도 신호가 없다면 케이블, 드라이버, 선택한 포트, FC 펌웨어와 MAVLink 출력 설정을 확인해.
4. 숫자 **1**을 눌러 기체를 손으로 천천히 기울일 때 롤·피치가 따라오는지 확인해. 숫자 **4**에서 자세 수신률, 전압, GPS 위성 수와 디코딩 오류를 볼 수 있어. USB 전원만 연결한 상태에서는 배터리 전압이나 전류 등 일부 항목이 표시되지 않을 수 있어. 위치가 확정되지 않으면 GPS 좌표도 비워 둬.
5. 연결됐는데 자세 계기가 비어 있다면 숫자 **4 → 계기 데이터 요청**을 한 번 눌러. 시동이 꺼진 ArduPilot 쿼드콥터에서 최근 HEARTBEAT를 확인한 경우만 활성화돼. 요청 후 실제 수신률을 확인해. 센서가 없거나 FC가 해당 메시지를 제공하지 않으면 계속 빈칸으로 남아.
6. 결과를 **CSV 저장**으로 남긴 뒤 **연결 해제**를 눌러. USB 기록은 source 열에 **USB**로 표시돼. 케이블 오류 또는 마지막 HEARTBEAT로부터 3.2초 초과 시 포트를 닫고 실시간 계기를 비워. 이전 기록은 다시 연결하거나 소스를 바꾸기 전에 저장할 수 있어. 자동으로 다른 장치에 연결하지 않아.

### USB 통신 범위

기본 동작은 수신 전용이야. **계기 데이터 요청**을 누를 때만 현재 FC의 시스템·컴포넌트 ID로 MAVLink REQUEST_DATA_STREAM 5개를 보내. 요청 주파수는 자세(EXTRA1) 10 Hz, 위치(POSITION) 5 Hz, 시스템 상태(EXTENDED_STATUS)·배터리 등(EXTRA3)·출력 채널(RC_CHANNELS) 각각 2 Hz야. 이 요청은 해당 통신 링크의 메시지 전송 주기에 영향을 줘. 실제 전송 주기는 FC 설정과 부하에 따라 달라져.

USB 모니터는 GCS HEARTBEAT를 전송하지 않아. 통신 두절 시 기체를 제어하는 용도로 사용하지 마. 이 버전은 FC에 직접 연결하는 단계까지 지원해. ELRS 송신 모듈 단독 구동, 무선 연결과 실기체 조종은 지원하지 않아. 포트 연결·해제와 오류 처리, MAVLink 해석과 조종 잠금은 모의 장치와 메모리 루프백에서 시험했어. 실제 보드·USB 드라이버 호환성은 별도 확인이 필요해.

## IEA Quad X 적용과 확인

**Start-IEA.cmd**를 실행하면 새 SITL 세션에 IEA 기체 모델을 적용해. 이전 세션을 유지한 상태에서 다시 실행하면 기존 기체에 연결돼. 가상 기체를 착륙시키고 시동 해제를 확인한 뒤 필요한 기록을 저장해. 기존 SITL 터미널에서 Ctrl+C를 누르고 GCS를 닫은 다음 통합 실행기를 한 번만 실행해.

GCS에서 **4 → 연결 설정**을 열어. 시동이 꺼진 로컬 SITL이 확인되면 **기체 사양** 15개와 **제어기 튜닝** 11개를 읽어. **사양 일치 26 / 26**은 읽은 설정값이 허용 범위에 들어왔다는 뜻이야. 호버 추력의 학습은 그대로 두고 표시할 때 초기값에서 ±1.5%p를 허용해. 차이가 큰 값은 주황색으로, 응답이 없는 항목은 — 로 표시해. 이 화면은 읽기 전용이야. 비행 안정성은 아래 시험으로 따로 확인해.

### 3 m 이륙 비교 시험

1. ZIP 전체를 풀고 **Test-IEA.cmd**를 실행해. Ubuntu-24.04에 이전에 빌드한 `~/ardupilot/build/sitl/bin/arducopter`와 pymavlink가 설치된 `~/venv-ardupilot`이 필요해. 시뮬레이터를 새로 빌드하거나 GCS를 따로 열 필요는 없어.
2. 이전 기본 설정(baseline)과 새 설정(candidate)으로 각각 독립된 가상 기체를 시작해. 인하대 출발점과 1 kg 기체 모델은 같아. 각 프로세스의 소켓 소유권과 설정을 확인하고, GPS와 정상 시동 검사를 거친 다음 GUIDED에서 3 m 이륙을 요청해. 이륙 명령부터 시뮬레이션 시간으로 15초간 관찰하고 LAND로 착륙시켜. 높이가 4.5 m를 넘거나 롤 또는 피치가 25°를 넘으면 즉시 시험을 중단하고 착륙을 요청해.
3. **Finished**가 표시되면 `test-results/<실행 시각>/summary.json`을 확인해. 각 설정에 대해 CSV와 시작 로그도 남겨. 창에 **CHECK**가 표시되면 먼저 `error`(실행·통신 문제)와 `failures`(시험 기준 미충족)를 구분해. `peak_before_land_m`은 착륙 요청 전 최고점, `peak_recorded_m`은 요청 이후까지 포함한 전체 최고점이야. `early_stop`이 참이면 15초 시험을 도중에 중단했어.

| 항목 | 이번 시뮬레이션의 임시 합격 기준 |
|---|---|
| 고도 | 착륙 요청 전 최고 3.50 m 이하, 마지막 5초 내내 2.75~3.25 m |
| 흔들림 | 마지막 5초 동안 롤·피치 각각의 RMS(실효값) 2° 이하 |
| 모터 출력 | 마지막 5초에 4개 중 하나라도 1,150 µs 이하인 샘플이 10% 미만 |
| 기록 및 착륙 | 관측 중 고도 표본 간격 0.3초 이하, 착륙 후 LAND 모드와 시동 해제, 상대 고도 ±0.5 m 이내 |

출력은 MAVLink의 환산값이야. 1,150 µs는 이전 이상 기록에서 반복된 값이고 출력 하한 근처에 오래 머무는지 확인하기 위해 사용해. 위 기준은 이 프로젝트의 짧은 무입력 호버 시험에만 적용해. **PASS** 한 번으로 키보드 급조작이나 외란, 실기체의 안정성까지 판단할 수 없어. 비행 시험 중에는 일반 GCS에서 조종할 수 없어. 두 시험의 내부 로그와 설정은 WSL의 `~/.local/state/iea-gcs/tests` 아래에 따로 저장해.

#### 2026년 12월 23일 시험 결과

같은 ArduCopter SITL에서 각 설정으로 한 번씩 시험했어. 20 Hz로 기록했고, 이전 설정은 고도 제한을 넘어 3.9초에 LAND를 요청했어. 요청 뒤에도 3.6초간 더 상승했어. 새 설정은 15초에 LAND를 요청했고 두 기체 모두 착륙하고 시동을 해제했어.

| 측정 항목 | 이전 설정 | 새 설정 |
|---|---:|---:|
| 착륙 요청 전 최고 고도 | 4.693 m | 3.143 m |
| 전체 최고 고도 | 25.763 m | 3.143 m |
| 처음 3.9초 동안 롤 / 피치 RMS | 0.445° / 0.346° | 0.103° / 0.089° |
| 이륙 명령 후 10~15초 호버 고도 | 시험 조기 중단 | 2.997~2.999 m |
| 3 m 이륙 시험 | CHECK | PASS |

초기 자세는 두 기체가 모두 GUIDED였던 첫 78개 표본을 비교했어. 각도 RMS에는 의도한 기울기와 센서 오차도 포함돼. 고도는 시뮬레이터가 보낸 상대 고도야. [시험 그래프 보기](IEA-SITL-3m.png)

### 새 제어기 설정의 근거

ArduCopter 4.7 이상을 대상으로 한 **SITL 시험용 초기값**이야. 4.6 이하에서는 수직 가속도 제어 변수 이름과 배율이 달라. 비교 시험에서 필요한 변수가 없거나 실제 값이 다르면 해당 기체에 이륙 명령을 보내지 않아.

| 제어 항목 | 시험 초기값 | 선정 근거 |
|---|---|---|
| 호버 추력 MOT_THST_HOVER | 0.117 | 아래 기체 모델의 호버 추력 비율에서 추정. 실제 학습값은 비행으로 확인 |
| 전압 보상 범위 | 13.2~16.8 V | 4S 전압 기준. 배터리 경보나 비상 착륙 임계값과 별개 |
| 수직 가속도 PSC_D_ACC_P, I | 0.0117, 0.0234 | 초기 호버 추력 추정치의 0.1배, 0.2배 |
| 롤·피치 각속도 P, I, D | 0.03375, 0.03375, 0.00090 | 진동에 대한 시험 후보로 기준값 0.135, 0.135, 0.0036을 두 번씩 절반으로 줄였어 |

이전 설정은 새로 시작한 0.5.1 모델의 기본값을 재현해. 과거의 학습값과 조종 입력까지 재생하지는 않아. 여러 값을 함께 바꿔서 두 설정의 결과를 비교하므로, 개선되더라도 원인을 한 변수로 단정할 수 없어.

### DShot600 확인

1. 새 버전의 전체 폴더에서 **Start-IEA.cmd**로 새 SITL 세션을 시작해. GCS 단독 실행이나 기존 SITL에 재접속하는 경우에는 기체 설정이 바뀌지 않아.
2. GCS의 **4 → 연결 설정 → ESC 구동 방식**에서 **SITL 응답**이 **DShot600**인지 확인해. 목표값만 표시되면 아직 확인 전이야. MAVProxy 명령창에서 `param show MOT_PWM_TYPE`을 입력해도 돼. DShot600의 설정값은 `6`이야.
3. 응답이 PWM이면 이전 SITL 세션이 실행 중인지, 새 버전의 통합 실행기를 사용했는지 확인해. 설정 변경은 시뮬레이터를 다시 시작해야 반영돼. 이전 설정과 로그는 별도 폴더에 유지돼.

GCS는 MAVLink로 비행 명령을 보내고, ArduCopter가 모터 출력을 계산해. DShot은 FC에서 ESC로 보내는 디지털 제어 신호의 규격이야. 이번 버전은 SITL 시작 파일 `sitl/iea.parm`에 `MOT_PWM_TYPE 6`을 지정해. DShot600은 600 kbit/s를 뜻해. 양방향 DShot이나 ESC RPM 피드백은 설정하지 않았어.

이 확인은 시뮬레이터의 파라미터를 대상으로 해. 실제 FC 출력 핀의 파형과 ESC 동작은 검증할 수 없어. 실기체에서는 FC의 해당 출력과 ESC가 DShot600을 지원하는지 별도로 확인해야 해. 이 프로젝트의 시뮬레이션 설정 파일은 실기체에 올리지 마.

### 기체 모델

| 항목 | 모델에 적용한 값 | 근거 |
|---|---|---|
| 배터리 포함 이륙 중량 | 1.000 kg | 시뮬레이션 목표 중량 |
| 대칭 Quad X | 모터 간 대각선 400 mm | 설계 확정 전 임시값 |
| ESC 제어 프로토콜 | DShot600 | SITL 기본값, MOT_PWM_TYPE = 6 |
| 모터 | SunnySky X2216 III 880KV 4개 | 구입 사양, 제조사 시험표로 호버 동작 근사 |
| 프로펠러 | 지름 10인치, 원판 면적 합계 0.202683 m² | 피치는 APC 10×4.7로 가정 |
| HRB 4S LiPo | 공칭 14.8 V, 시작 16.8 V, 4,000 mAh | 모델에는 4 Ah, FC에는 4,000 mAh로 입력 |

1 kg을 4개 모터가 고르게 지탱하면 모터당 250 gf가 필요해. SunnySky의 14.8 V 정지 추력 시험에서 200 gf의 1.3 A와 300 gf의 2.3 A 사이를 선형 보간했어. 모터당 약 1.8 A, 합계 약 7.2 A와 106.56 W를 호버 기준으로 썼어. 실제 전류는 전압과 부하 등에 따라 달라져. 전자장치 소비 전력과 배터리 실측 특성은 포함하지 않았어.

SITL은 모터 KV를 직접 입력받지 않아. 전압의 제곱에 비례하는 정지 추력 근사와 시험표의 단시간 최대 추력 1,650 gf를 이용해 완충 상태의 호버 추력 비율을 (250 / 1,650) × (14.8 / 16.8)² ≈ 0.1176으로 잡았어. 이 값은 시뮬레이터 내부의 추력 비율이야. 조종기 스로틀이나 실제 FC의 MOT_THST_HOVER 값으로 사용하면 안 돼.

항력, 배터리 내부 저항, 관성 등 미측정 항목은 ArduPilot의 기본 모델과 자동 계산을 사용해. 제어기 변경은 가상 기체에만 적용해. 안전 검사, 실기체 설정, ELRS 설정은 유지해. 이 모델로 실기체 비행시간이나 안정성을 보증할 수 없어.

실행기는 `sitl/iea-x.json`과 `sitl/iea.parm`을 검사하고 WSL의 `~/.local/state/iea-gcs/quad-x-<설정별 식별값>` 안에서 SITL을 실행해. 기존 시뮬레이터와 별도로 설정과 로그를 저장하고, 같은 사양으로 재시작하면 해당 폴더를 다시 사용해. 기존 EEPROM을 지우지 않아. **IEA-GCS.pyw**만 열면 GCS만 실행돼.

## 인하대학교 시작 위치

**Start-IEA.cmd**가 새로 시작하는 ArduCopter SITL의 출발점은 인하대학교 인천캠퍼스 대표 좌표(북위 37.44941°, 동경 126.65343°)야. 시뮬레이션의 초기 해발 고도는 20 m로 정했고, 기수는 북쪽(0°)을 향해. 고도는 가상 설정값이야. 이륙 버튼의 3 m는 홈 기준 상대 고도야.

비행 화면과 비행 경로 화면 상단의 좌표는 MAVLink로 들어온 현재 위치야. GPS가 갱신되기 전에는 수신 대기로 표시해. 시작점에서 450 m 이내면 인하대학교, 그 밖은 다른 위치로 표시해. 450 m는 화면 표시 기준이야. 비행 경로나 허용 범위를 제한하지 않아.

기존 SITL이 실행 중이면 시작 위치를 그대로 유지해. 이전 위치에서 시작한 세션은 먼저 가상 기체가 지상에 있고 시동이 꺼졌는지 확인하고 필요한 기록을 저장해. 기존 시뮬레이터의 터미널에서 Ctrl+C로 종료하고 GCS를 닫은 뒤 **Start-IEA.cmd**를 실행해. 지도에서 기체를 찾기 어려우면 MAVProxy에서 기체 추적을 켜거나 지도를 축소해.

## 바로 시작하기

ZIP을 새 폴더에 전부 풀어. 기존 프로젝트에 덮어쓸 필요 없어. Windows용 Python 3.13 x64가 필요해. 패키지가 없으면 첫 실행 때 설치 여부를 물어봐. 동의하면 실행 파일 옆 전용 폴더에 PySide6-Essentials, pymavlink, pyserial을 설치해.

| 현재 상태 | 실행할 파일 |
|---|---|
| FC 없이 모의 수신 또는 실물 FC USB 모니터 | **Connect-FC.cmd** |
| 두 설정의 3 m 이륙 비교 시험 | **Test-IEA.cmd** |
| 전에 설치한 WSL Ubuntu 24.04의 SITL과 GCS를 함께 시작 | **Start-IEA.cmd** |
| SITL은 이미 실행 중이고 GCS만 새로 시작 | **IEA-GCS.cmd** |

GCS 창은 한 개만 열어 둬. 이전 버전이 실행 중이면 그쪽에서 먼저 착륙과 시동 해제를 확인해. 필요한 기록을 CSV로 저장하고 이전 GCS를 닫은 뒤 새 폴더에서 실행해. 함께 시작한 터미널은 비행 중에 계속 열어 둬.

### SITL 첫 비행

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
| 1 · 비행 화면 | 기체 자세, GPS 지도와 궤적, 상대 고도, 속도, 배터리, 출력 채널, 비행 모드 |
| 2 · 비행 경로 | 로컬 원점에서 동쪽과 북쪽으로 이동한 거리(m) |
| 3 · 텔레메트리 | 시간에 따른 계측값과 수신 상태 |
| 4 · 연결 설정 | USB 포트와 통신 속도, 수신 진단, 시뮬레이터 선택과 설정 |

SITL에서 배터리 전압과 출력은 시뮬레이터가 보고한 값이야. CH1~CH4와 CSV의 OUT1_us~OUT4_us는 MAVLink의 SERVO_OUTPUT_RAW 값이야. DShot을 선택해도 이 값은 µs 단위로 표시돼. 이 숫자에서 실제 DShot 비트 폭, 모터 RPM이나 추력을 읽어낼 수 없어.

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
| SERVO_OUTPUT_RAW | 5 Hz | 포트 0의 출력 채널 1~4를 MAVLink 환산값(µs)으로 표시 |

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
- gps_map.py가 GPS 지도 투영, 화면에 보이는 타일의 비동기 로딩, 경로와 기수 방향 표시를 담당해. tests/test_gps_map.py는 외부 서버에 접속하지 않고 모의 패킷과 PNG 응답으로 확인해.
- station.py가 데이터 소스 전환, TCP 연결과 재접속, UDP 수신, MAVLink 데이터 해석과 기록을 처리해.
- fc_serial.py가 Windows COM 포트 검색과 수신, 계기 요청과 모의 데이터 생성을 담당해. tests/test_usb.py에서 포트 오류, 시뮬레이터 분리, 모의 수신, MAVLink 요청 범위를 검사해.
- sitl_control.py가 SITL 확인, 이착륙, 키보드 제어와 정지 처리를 담당해.
- tests/test_keyboard.py는 가상 통신 상대와 Qt 키 이벤트로 조작과 연결 단절을 확인해.
- sitl/compare.py는 WSL 비교 시험을 실행해. tests/test_compare.py는 합성 MAVLink 응답으로 시험 절차와 중단 조건을 확인해.
- flight.py가 내장 가상 FC와 MAVLink 인코딩을 담당해.
- tests/test_vector.py에서 통신, 기록, 화면을 검사해. 실제 무선 구간과 실기체 비행은 검증 범위에 포함되지 않아.

## 참고 문서

- [ArduPilot과 Windows 연결](https://ardupilot.org/planner/docs/mission-planner-connect.html)
- [MAVLink HEARTBEAT](https://mavlink.io/en/services/heartbeat.html)
- [pySerial 직렬 포트](https://pyserial.readthedocs.io/en/latest/pyserial_api.html)

- [ArduCopter 초기 튜닝과 호버 안정성 확인](https://ardupilot.org/copter/docs/initial-tuning-flight.html)
- [ArduCopter 튜닝 준비와 배터리 전압 보상](https://ardupilot.org/copter/docs/setting-up-for-tuning.html)
- [인하대학교 인천캠퍼스 좌표](https://mapcarta.com/W472447787)
- [ArduPilot 시뮬레이터 시작 옵션](https://github.com/ArduPilot/ardupilot/blob/master/Tools/autotest/sim_vehicle.py)
- [ArduPilot DShot 설정과 호환성](https://ardupilot.org/copter/docs/common-dshot-escs.html)
- [ArduCopter MOT_PWM_TYPE 설정값](https://ardupilot.org/copter/docs/parameters.html#mot-pwm-type-output-pwm-type)
- [MAVLink SERVO_OUTPUT_RAW 단위](https://mavlink.io/en/messages/common.html#SERVO_OUTPUT_RAW)
- [SunnySky X2216 III 880KV 시험표](https://en.rcsunnysky.com/x-fixedwingseries/44.html)
- [ArduPilot 기체 모델](https://github.com/ArduPilot/ardupilot/blob/master/libraries/SITL/SIM_Frame.cpp)
- [ArduPilot 모터 모델](https://github.com/ArduPilot/ardupilot/blob/master/libraries/SITL/SIM_Motor.cpp)
- [ArduCopter GUIDED 명령](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html)
- [ArduPilot SITL과 GCS 연결](https://ardupilot.org/dev/docs/using-sitl-for-ardupilot-testing.html)
- [MAVLink 메시지 전송 주기 요청](https://ardupilot.org/dev/docs/mavlink-requesting-data.html)
- [MAVLink 공통 메시지 정의](https://mavlink.io/en/messages/common.html)
