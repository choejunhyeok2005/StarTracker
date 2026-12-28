# 웹 대시보드

main.py를 실행하면 기존 카메라 스트림과 같은 서버(8000 포트)에서 대시보드가 열립니다.
같은 네트워크의 휴대폰이나 PC 브라우저에서 접속합니다.

```
http://<라즈베리파이 IP>:8000/ui
```

시작할 때 콘솔에 `[Main] Dashboard available at http://…:8000/ui`가 출력됩니다.

## 화면

| 칸 | 내용 |
|---|---|
| 촬영 설정 | 장노출 시간과 촬영 장수: 현재 값, 입력칸, −/+ 버튼, 자주 쓰는 값 버튼(5~60초, 3~60장), 노출 합계, config.py 값으로 되돌리기 |
| 촬영 진행 | 저장한 장수 / 전체 장수, 이번 시퀀스의 노출 시간, 보정 횟수, 연속 솔빙 실패, 마지막 보정 오차 |
| 추적 | ALT·AZ 목표, 현재, 오차(허용오차 안이면 초록, 2배 안이면 노랑, 그 밖이면 빨강) |
| IMU | 정상 / 복구 중 / 정지, 읽기 지연·값 튐 복구 횟수, 복구 성공·실패 |
| 최근 기록 | tracking JSON에 쌓이는 최근 이벤트 12개(사진 저장, 안정 대기, IMU 복구 등) |
| 카메라 | 미리보기 스트림. 촬영이 카메라를 쓰는 동안은 숨김 |

1초마다 갱신합니다. 오른쪽 위 `야간` 버튼은 화면을 빨간색으로 바꿉니다(브라우저에 기억).

## 장노출 시간과 촬영 장수 바꾸기

| 값 | config.py 이름 | 범위 |
|---|---|---|
| 장노출 시간 | `PIPELINED_EXPOSURE_SECONDS` | `PIPELINED_EXPOSURE_MIN_SECONDS`(1초) ~ `PIPELINED_EXPOSURE_MAX_SECONDS`(120초) |
| 촬영 장수 | `PIPELINED_FRAME_COUNT` | `PIPELINED_FRAME_COUNT_MIN`(1장) ~ `PIPELINED_FRAME_COUNT_MAX`(100장), 정수만 |

- **다음 촬영 시퀀스부터** 적용됩니다. 촬영 중에 바꿔도 지금 시퀀스는 시작할 때의 값으로
  끝까지 찍습니다. 화면의 `이번 시퀀스 노출`과 `저장 / 전체 장수`가 지금 찍는 값입니다.
- `노출 합계`는 장수 × 노출 시간입니다. 솔빙, 안정 대기, 파일 저장 시간은 들어 있지 않습니다.
- 바꾼 값은 `data/capture_settings.json`에 저장되고, main.py를 다시 켜도 config.py 값 대신 쓰입니다.
  바꾸지 않은 값은 계속 config.py를 따릅니다. 시작 콘솔에
  `[Settings] frame_count=… from data/capture_settings.json`처럼 출력됩니다.
- `config.py 값으로 되돌리기`를 누르거나 이 파일을 지우면 두 값 모두 config.py 값으로 돌아갑니다.
  파일의 값이 잘못되었거나 범위를 벗어나면 그 값만 무시하고 config.py 값을 씁니다.
- 한 번에 두 값을 보낼 때 하나라도 잘못되면 둘 다 바꾸지 않습니다.
- config.py 자체는 고치지 않습니다.

노출 중에는 피드포워드만 축을 움직입니다(`TRACKING_HOLD_FEEDBACK_DURING_EXPOSURE`).
스텝 비율(`ALT/AZ_STEP_RATIO`)을 아직 재지 않았으므로 노출이 길수록 별이 더 늘어날 수
있습니다. 길게 바꾸기 전에 스텝 비율 측정(CALIBRATE_STEPS.md)을 먼저 하는 것이 좋습니다.

## API

| 경로 | 설명 |
|---|---|
| `GET /` | MJPEG 스트림(기존과 같음) |
| `GET /health` | `{"status": "running", "streaming": …}` |
| `GET /ui` | 대시보드 |
| `GET /api/status` | 대시보드가 읽는 상태 JSON |
| `GET /api/settings` | 촬영 설정 JSON |
| `POST /api/settings` | `{"exposure_seconds": 20}`, `{"frame_count": 12}`, 둘 다, 또는 `{"reset": true}` |

```bash
curl -X POST -H 'Content-Type: application/json' \
     -d '{"exposure_seconds": 20, "frame_count": 12}' http://<IP>:8000/api/settings
```

범위를 벗어난 값, 정수가 아닌 장수, 모르는 항목은 400, JSON이 아닌 요청은 415로 거부하고 아무것도 바꾸지 않습니다.

## 안전과 한계

- 비밀번호가 없습니다. 같은 네트워크의 누구나 보고 노출 시간을 바꿀 수 있습니다.
  공용 Wi-Fi에서는 쓰지 마십시오.
- 다른 웹사이트가 몰래 값을 바꾸지 못하도록 설정 변경은 `application/json` 요청만 받습니다
  (일반 HTML 폼으로는 보낼 수 없고, 서버는 CORS를 허용하지 않습니다).
- 모터, 추적 시작·중지는 대시보드에 없습니다. 지금처럼 BLE 조이스틱으로 합니다.
- 상태 API는 읽기만 합니다. 추적 상태 잠금은 잡지 않고, 최근 기록을 복사할 때만 기록 파일의
  잠금을 잠깐 잡습니다(이벤트 하나를 쓰는 시간 정도).
- 촬영(목표 사진, 장노출)이 시작되면 미리보기 스트림이 끝납니다. 예전에는 열린 스트림이
  촬영용으로 설정된 카메라에서 계속 프레임을 가져가려 했습니다. 미리보기는 지금처럼 BLE 재연결 등
  `start_streaming()`이 다시 불릴 때 돌아옵니다.

## 파일

| 파일 | 역할 |
|---|---|
| `services/web_server.py` | 경로 추가. `create_streaming_app(camera)`만 부르면 예전 경로만 있음 |
| `services/dashboard.html` | 화면(외부 파일·인터넷 필요 없음) |
| `services/dashboard_status.py` | 상태 JSON 만들기 |
| `services/capture_settings.py` | 노출 시간·장수 검사, 저장, 불러오기 |
| `tests/test_web_dashboard.py` | 설정, 시퀀스 적용 시점(1장 시퀀스 포함), 스트림 정리, 상태, HTTP 경로 테스트 |
