"""맵 단계의 한 세션. 재는 방법이 같도록 session.py를 그대로 쓰고, 월드 이름·녹화·범퍼만 끼워 넣는다. 맵 이름은 환경 변수 MAP.
session.py가 바뀌어 바꿀 곳을 못 찾으면 바로 멈춘다."""
import os
import map_stage, recorder
F = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'session.py'); M = os.environ.get('MAP', '')
CHANGE = [("GZ = gz_request.Requester()", "REC = recorder.Recorder(); GZ = gz_request.Requester()"),
          ("'/world/mdf_arena/dynamic_pose/info'", "f'/world/{MAP}/dynamic_pose/info'"), ("GZ('/world/mdf_arena/' + service, req)", "GZ(f'/world/{MAP}/' + service, req)"),
          ("\nip = n.create_publisher(", "\nfrom irobot_create_msgs.msg import HazardDetectionVector as Hz\nn.create_subscription(Hz, 'hazard_detection', lambda m: S.update(hit=True) if S['log'] and any(d.type == 1 for d in m.detections) else None, Q)      # 1 = 범퍼가 눌림\nip = n.create_publisher("),
          ("\nmake('person',", "\nmap_session.camera(gz_call, EntityFactory)\nmake('person',"),
          ("w0, c0 = time.time(), cpu(); status,", "REC.start(f'{VID}/{c}_{scene}_{BLOCK}.mp4'); w0, c0 = time.time(), cpu(); status,"),
          ("cpu() - c0; walk(0.);", "cpu() - c0; walk(0.); sim_wait(.6); frames = REC.stop(); assert frames, '녹화된 그림이 없음';"),
          ("(gapmin <= 0 and not", "(gapmin <= WALLS_TOUCH and not")]


def source():
    s = open(F, encoding='utf8').read()
    for a, b in CHANGE:
        assert s.count(a) == 1, f'session.py에서 바꿀 곳을 못 찾음: {a!r}'
        s = s.replace(a, b)
    return s


def camera(gz_call, EntityFactory):
    """위에서 내려다보는 카메라. 화면 왼쪽이 +y"""
    x, y, z = map_stage.MAPS[M]['cam']; f = EntityFactory(); f.pose.position.x, f.pose.position.y, f.pose.position.z = x, y, z; f.pose.orientation.w = 1.
    f.sdf = f'<sdf version="1.9"><model name="study_cam"><static>true</static><link name="l"><sensor name="c" type="camera"><pose>0 0 0 0 1.5708 0</pose><always_on>1</always_on><update_rate>{recorder.FPS}</update_rate><topic>{recorder.TOPIC}</topic><camera><horizontal_fov>{map_stage.FOV}</horizontal_fov><image><width>{recorder.W}</width><height>{recorder.H}</height><format>R8G8B8</format></image><clip><near>0.05</near><far>60</far></clip></camera></sensor></link></model></sdf>'
    gz_call('create', f, 'study_cam')


if __name__ == '__main__':
    import map_session, sys
    W = map_stage.setup(M); VID = os.path.splitext(sys.argv[3])[0] + '_video_raw'; os.makedirs(VID, exist_ok=True)
    exec(compile(source(), F, 'exec'), {'__name__': '__main__', '__file__': F, 'recorder': recorder, 'map_session': map_session, 'MAP': M, 'VID': VID, 'WALLS_TOUCH': W.touch})
