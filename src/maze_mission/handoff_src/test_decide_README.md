# test_decide - 1안 / 2안 정하기 테스트

이 폴더는 **어느 방식으로 갈지 정하는 테스트만** 합니다. 기록은 `station_test_...` 로 따로 남습니다.
자세한 순서와 고르는 규칙: `DECISION_TEST.md`. 결과 적기: `decision_sheet.csv` (엑셀).

준비: 맨 위 폴더에서 `1_send_code_to_pi.bat` → `2_robot_camera_check.bat` 를 먼저.

| 파일 | 언제 | 하는 일 |
|---|---|---|
| `T1_keyboard_part_test.bat` | 부품 테스트 1안 | 판을 눌러 키가 한 번씩 찍히는지 (10번) |
| `T2_finger_part_test.bat` | 부품 테스트 2안 | 출구 카메라가 손가락 숫자 읽는지 (10번) |
| `T3_plan1_robot.bat` + `T3_plan1_pc.bat` | 전체 1안 (1, 3, 5번째 판) | 로봇 창 먼저, 그다음 노트북 창에서 순서 말하기 |
| `T4_plan2_robot.bat` + `T4_plan2_pc.bat` + `T4_plan2_exitcam.bat` | 전체 2안 (2, 4, 6번째 판) | 로봇 창 → 노트북 창 → 출구 카메라 창 |
| `T9_get_logs_and_report.bat` | 6판 다 끝나고 | 파이 기록 가져와서 `test_decide\reports` 에 표 |

- 마이크가 안 되면: 명령 창에서 `T3_plan1_pc.bat 기린,강아지,코끼리` 처럼 순서를 직접.
- 위험하면 맨 위 `STOP_robot.bat`.
- 정한 뒤: 맨 위 `settings.bat` 의 `PLAN` 을 고치고 `full_run` 폴더로.
