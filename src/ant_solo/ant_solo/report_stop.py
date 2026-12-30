"""공통 8. AMR을 멈추고 관제에 알리기."""


def report_stop(r, drive_state, reason='', position=None):
    """로봇을 멈추고 상태를 알린다. 부른 뒤에도 로봇은 멈춘 상태다.

    drive_state: 화면에 보일 상태 (예: '막힘')
    reason:      이유 코드 (예: 'BLOCKED')
    position:    막은 물체의 위치 (x, y). 모르면 None
    """
    # 목표 속도를 0으로 한다. 경로의 시각도 함께 멈춘다
    r.pause()

    # 관제와 임무 노드가 볼 수 있게 상태를 보낸다
    r.state(drive_state, reason, position)
