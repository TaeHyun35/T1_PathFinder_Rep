rem ===== 여기만 고치세요 =====
set PI=192.168.137.4
set PI_USER=raspberry
rem 1안 피코 포트 (장치 관리자 - 포트(COM)). 피코가 와이파이면 --keys-url http://피코IP/keys
set KEYS=--keys-serial COM4
rem 문 (피코+모터, 정해지면). 예: --door-serial COM5 --door-cmd OPEN   또는 --door-url http://피코IP/open   비우면 화면에만 표시
set DOOR=
rem 2안 출구 카메라 번호 (노트북 웹캠 0, USB 카메라 보통 1)
set CAM=0
rem 시나리오 전체(full_run)에서 쓸 방식: keys = 1안, gesture = 2안  (테스트로 정한 뒤 고치기)
set PLAN=keys
