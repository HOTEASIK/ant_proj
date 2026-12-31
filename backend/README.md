# 자재 배송 터틀봇 서버

건설 현장 작업자가 웹페이지에서 자재를 부르면 터틀봇(robot4, robot5)에 배송을 배정하는 서버와 웹 화면입니다.
FastAPI, MongoDB(pymongo 비동기), ROS 2 Jazzy를 씁니다.

## 폴더 구조

```
server/
├── app/
│   ├── main.py          시작하는 곳. 켜질 때 없는 컬렉션을 만든다
│   ├── core/            설정, DB 연결, 오류 응답, ROS 연결
│   ├── routes/          주소. 바로 services를 부른다
│   ├── services/        규칙. 거절, 재고, 로봇 배정이 모두 여기 있다
│   ├── repositories/    DB에 읽고 쓰기. 컬렉션마다 파일 하나
│   ├── schemas/         화면과 주고받는 값의 모양
│   ├── models/          DB에 저장하는 문서의 모양
│   ├── templates/       HTML (로그인, 작업자, 관리자)
│   └── static/          JavaScript, CSS
├── tests/               테스트 29개
├── API_명세서_v3.md      주소 전체 목록
└── requirements.txt
```

## 실행

MongoDB가 켜져 있어야 합니다. 로봇 위치와 카메라를 받으려면 ROS 환경이 설정된 터미널에서 켭니다.

```bash
cd ~/Downloads/turtle_server/server && ../venv/bin/python -m uvicorn app.main:app --port 8000
```

| 주소 | 화면 |
|---|---|
| http://127.0.0.1:8000/ | 로그인 (이름 + 인부 ID) |
| http://127.0.0.1:8000/worker | 작업자 |
| http://127.0.0.1:8000/admin | 관리자 |
| http://127.0.0.1:8000/docs | API 시험 |

DB가 비어 있으면 `/docs`에서 모드(`POST /api/mode`) → 관리자(`POST /api/workers`, role "관리자") 순서로 먼저 넣어야 로그인할 수 있습니다.

## 테스트

임시 MongoDB를 따로 띄우므로 진짜 DB는 바뀌지 않습니다.

```bash
cd ~/Downloads/turtle_server/server && ../venv/bin/python -m pytest tests
```

## 아직 연결되지 않은 것

- 로봇에게 보내는 명령(`core/ros.py`)은 로그만 남깁니다. **비상정지를 눌러도 실제 로봇은 멈추지 않습니다.**
- 로봇의 상태(`robot_service.update_status`)와 진행 상황(`delivery_service.report`)을 받는 코드가 없어, 실제 서버에서는 호출이 '요청됨'에서 멈춥니다.
- ArUco 스캔 결과를 저장하는 코드가 없습니다.
