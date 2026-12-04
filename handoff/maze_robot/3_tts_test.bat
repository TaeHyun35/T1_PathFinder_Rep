@echo off
chcp 65001 >nul
cd /d %~dp0
echo 노트북 소리 테스트 = 미션 때 말하기와 같은 방식 (블루투스 스피커를 노트북 소리 출력으로 고른 뒤 실행)
echo 블루투스 스피커는 깨는 동안 앞소리가 잘려서, 문장 앞에 0.8초 쉼을 넣습니다.
powershell -NoProfile -Command "Add-Type -AssemblyName System.Speech; $s = New-Object System.Speech.Synthesis.SpeechSynthesizer; try { $s.SelectVoice('Microsoft Heami Desktop') } catch {}; foreach ($t in @('기린을 발견했습니다, 숫자는 4입니다','비밀번호 입력 위치를 발견했습니다','탈출했습니다')) { $p = New-Object System.Speech.Synthesis.PromptBuilder([Globalization.CultureInfo]'ko-KR'); $p.AppendBreak([TimeSpan]::FromMilliseconds(800)); $p.AppendText($t); $s.Speak($p) }; $s.Dispose()"
echo 끝. 앞이 아직 잘리면 알려 주세요 (쉼을 더 길게). 소리가 안 나면: 윈도우 설정 - 소리 - 출력 장치
pause
