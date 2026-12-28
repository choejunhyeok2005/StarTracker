# Pi 백업 파일 (2026-12-28 수집)

Pi `luckyberry`의 `/home/esc0/StarTracker_PID_test/StarTracker_EL_Tuning_v1`에 쌓인
`*.before_*` 백업 54개를 2026-12-28 21:07(KST)에 그대로 받은 것이다. `data/` 폴더는 받지 않았다.

- 파일 이름: `<원래 파일>.before_<수정 이름>_<날짜>`. 그 수정을 하기 직전의 파일이다.
- 폴더 구조는 Pi 프로젝트와 같다.
- `MANIFEST.txt`: Pi에서 본 크기, 수정 시각, 경로
- `SHA256SUMS.txt`: Pi에서 계산한 해시. 이 폴더에서 `sha256sum -c SHA256SUMS.txt`로 확인한다.
- `HASH_CHECK.txt`: PC에서 받은 직후 확인한 결과(54개 OK)
- `.gitattributes`: 줄바꿈을 바꾸지 않게 해서 해시가 그대로 맞게 한다.

되돌릴 때는 원하는 백업을 원래 이름으로 복사한다. 예: `config.py.before_tolerance_20261228` → `config.py`.
코드 폴더 `StarTracker_EL_Tuning_v1/.gitignore`는 `*.before_*`를 무시하므로, 백업은 이 폴더에만 둔다.
