@echo off
chcp 65001 >nul
cd /d %~dp0
py -3.11 -m venv .venv || python -m venv .venv
.venv\Scripts\python -m pip install --upgrade pip
.venv\Scripts\python -m pip install -r pc\requirements.txt
rem 음성 모델: 폴더에 없으면 인터넷에서 받기 (깃허브에서 받은 경우, 약 2.3 GB)
if not exist pc\models\qwen3-asr-0.6b\config.json .venv\Scripts\python -c "from huggingface_hub import snapshot_download; snapshot_download('Qwen/Qwen3-ASR-0.6B', local_dir=r'pc\models\qwen3-asr-0.6b')"
if not exist pc\models\whisper\small.pt .venv\Scripts\python -c "import whisper; whisper.load_model('small', download_root=r'pc\models\whisper')"
echo.
echo 설치 끝. 다음: 9_sim_test.bat (로봇 없이 확인)
pause
