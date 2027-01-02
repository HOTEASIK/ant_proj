# 반응 지연 사후 분석 도구 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans. 사용자가 이 세션에서 직접 만들기를 골랐다.

**Goal:** 주행 기록(rosbag)을 넣으면 반응이 늦은 구간과 순간을 알려 주는 명령줄 도구를 만든다.

**Architecture:** 계산은 ROS 없는 `latency_core.py`, 읽기는 `bag_reader.py`, 출력과 비교는 `analyze.py`. `sysprobe.py`는 `/proc`을 1초마다 JSONL로 남기고 분석할 때 시각으로 합친다.

**Tech Stack:** Python 3.12, ROS 2 Jazzy(`rosbag2_py`, MCAP), numpy, pytest

**Spec:** `docs/superpowers/specs/2027-01-02-robot-latency-design.md`

## Global Constraints

- 모든 파일은 `solo_research/experiments/latency/`에 둔다.
- 기록은 읽기만 한다. 주행 토픽을 발행하지 않는다. 시스템 설정을 바꾸지 않는다.
- 커밋은 사용자가 한다 (`git commit`이 막혀 있음).
- 시험: `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -q`

## Review Focus

1. 같은 stamp가 되풀이됨 → 처음 나온 것끼리 짝지어 가짜 지연을 막는다 (Task 1)
2. 로봇이 서 있어 명령이 비는 기록 → 명령 공백을 손실로 세지 않는다. 손실은 센서만 센다 (Task 2)
3. 토픽이 없거나 메시지가 0개 → "없음"으로 쓰고 계속한다 (Task 2)
4. 시뮬레이션과 실물을 섞어 비교 → 거절하고 이유를 알린다 (Task 2)
5. 커널 기록이 없거나 시간대가 안 겹침 → 지연 분석은 그대로 하고 "커널 기록 없음"으로 쓴다 (Task 3)

## Tasks

- [x] **Task 1: `latency_core.py`** — `Msg(arrival, stamp)`, `match(src, dst)`, `summary(ms)`, `sensor_loss(msgs)`, `slowest(pairs, k=5)`. 시각은 초, 지연은 ms. 시험 먼저
- [x] **Task 2: `bag_reader.py`, `analyze.py`** — `read(path) -> Bag(name, sim, start, topics)`, `analyze(bag) -> dict`, `compare(before, after) -> dict`. 시험 먼저, 그다음 실제 기록 두 개로 2절의 값과 맞는지 확인
- [x] **Task 3: `sysprobe.py`, `analyze.join_sys(moments, samples)`** — 표준 라이브러리만. `/proc`의 CPU, 압박(PSI), UDP 손실, 페이지 폴트, 프로세스별 실행 대기. 시험 먼저, 그다음 5초 실행
- [x] **Task 4: `README.md`** — 실행법, 읽는 법, 결론 내리면 안 되는 것
