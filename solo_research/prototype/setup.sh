#!/bin/bash
# 처음 한 번만: 가상환경과 메시지 만들기
cd "$(dirname "$0")"; source ./env.sh; set -e
[ -d .venv ] || /usr/bin/python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -q "fastapi" "uvicorn" "websockets"
# ROS 메시지 생성기는 한글 경로에서 실패하므로 영문 임시 폴더에서 빌드한다
T=$(mktemp -d /tmp/ant_trial_XXXXXX); cp -r ant_interfaces "$T/src"
cmake -S "$T/src" -B "$T/build" -DCMAKE_INSTALL_PREFIX="$T/install" -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF >build.log 2>&1
cmake --build "$T/build" -j8 --target install >>build.log 2>&1
cp -r "$T/install" ./ ; rm -rf "$T"
echo "준비 완료"
