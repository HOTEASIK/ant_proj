"""지도를 DB(SQLite)에 넣고 꺼낸다. ROS 없이 동작한다.

사용법
  등록   python3 map_db.py ant.db add <map_id> <map.yaml> --dock X Y YAW [--use]
  목록   python3 map_db.py ant.db list
  선택   python3 map_db.py ant.db use <map_id>
  꺼내기 python3 map_db.py ant.db export <폴더>
"""
import argparse
import hashlib
import math
import os
import sqlite3
import sys
import tempfile
import time

import yaml

# 새 DB를 만들 때 쓰는 테이블 정의 (solo_research/data/schema.sql)
HERE = os.path.dirname(os.path.realpath(__file__))
SCHEMA = os.path.join(HERE, '..', '..', '..', 'solo_research', 'data', 'schema.sql')

# 지도 한 장을 넣는 명령. ?의 자리에 값이 차례로 들어간다
INSERT_MAP = """
INSERT INTO map (
    map_id, created_at, image, sha256, width, height, resolution,
    origin_x, origin_y, origin_yaw, mode, negate, occupied_thresh, free_thresh,
    dock_x, dock_y, dock_yaw
) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
"""


class MapError(Exception):
    """지도를 쓸 수 없는 이유를 담은 오류"""


def connect(path, create=False):
    """DB에 연결한다. create=True면 파일이 없을 때 새로 만든다."""
    is_new = not os.path.exists(path)
    if is_new and not create:
        raise MapError(f'DB 파일이 없음: {path}')
    if is_new and not os.path.exists(SCHEMA):
        raise MapError(f'새 DB를 만들 테이블 정의가 없음: {SCHEMA}')

    # isolation_level=None: 저장 시점(BEGIN, COMMIT)을 아래에서 직접 정한다
    connection = sqlite3.connect(path, isolation_level=None)
    connection.row_factory = sqlite3.Row  # 칸 이름으로 값을 꺼낼 수 있다
    connection.execute('PRAGMA foreign_keys = ON')
    connection.execute('PRAGMA busy_timeout = 3000')  # 다른 곳에서 쓰는 중이면 3초 기다린다
    if is_new:
        connection.execute('PRAGMA journal_mode = WAL')
        with open(SCHEMA, encoding='utf8') as schema_file:
            connection.executescript(schema_file.read())
    return connection


def pgm_size(data):
    """PGM(P5) 그림의 가로, 세로를 읽는다. 그림이 잘렸으면 MapError

    PGM의 머리글은 'P5 가로 세로 255' 네 단어다. 그 뒤에 칸마다 1바이트씩 이어진다.
    """
    words = []
    i = 0
    while len(words) < 4 and i < len(data):
        if data[i:i + 1] == b'#':       # 설명 줄은 건너뛴다
            i = data.find(b'\n', i) + 1 or len(data)
            continue
        if data[i:i + 1].isspace():
            i += 1
            continue
        end = i
        while end < len(data) and not data[end:end + 1].isspace():
            end += 1
        words.append(data[i:end])
        i = end

    if len(words) < 4 or words[0] != b'P5' or words[3] != b'255':
        raise MapError('8비트 PGM(P5) 파일이 아님')
    width = int(words[1])
    height = int(words[2])
    if len(data) - (i + 1) != width * height:
        raise MapError('PGM 크기가 머리글과 다름')
    return width, height


def add(connection, map_id, yaml_path, dock, use=False):
    """지도 파일(yaml + pgm)을 DB에 넣는다.

    dock: 충전독에 있을 때의 로봇 자세 (x, y, yaw)
    use:  True면 바로 쓰는 지도로 정한다
    """
    with open(yaml_path, encoding='utf8') as yaml_file:
        info = yaml.safe_load(yaml_file)
    folder = os.path.dirname(os.path.abspath(yaml_path))
    with open(os.path.join(folder, info['image']), 'rb') as image_file:
        image = image_file.read()

    width, height = pgm_size(image)
    resolution = float(info['resolution'])
    origin_x, origin_y, origin_yaw = map(float, info['origin'])
    dock_x, dock_y, dock_yaw = map(float, dock)

    # 넣기 전에 값이 말이 되는지 본다
    if abs(origin_yaw) > 1e-9:
        raise MapError('회전된 지도(origin yaw가 0이 아님)는 받지 않음')
    inside_x = origin_x <= dock_x < origin_x + width * resolution
    inside_y = origin_y <= dock_y < origin_y + height * resolution
    if not (inside_x and inside_y):
        raise MapError('충전 위치가 지도 밖')

    values = (map_id, time.time(), image, hashlib.sha256(image).hexdigest(), width, height, resolution,
              origin_x, origin_y, origin_yaw, info.get('mode', 'trinary'), int(info['negate']),
              info['occupied_thresh'], info['free_thresh'], dock_x, dock_y, dock_yaw)

    connection.execute('BEGIN IMMEDIATE')
    try:
        connection.execute(INSERT_MAP, values)
        if use:
            _use(connection, map_id)
        connection.execute('COMMIT')
    except BaseException:
        connection.execute('ROLLBACK')  # 하나라도 실패하면 모두 되돌린다
        raise


def _use(connection, map_id):
    """쓰는 지도를 바꾼다. BEGIN과 COMMIT은 부르는 쪽에서 한다."""
    # 달리는 중에 지도가 바뀌면 좌표가 틀려진다
    running = connection.execute(
        'SELECT 1 FROM mission WHERE result IS NULL AND started_at IS NOT NULL').fetchone()
    if running:
        raise MapError('진행 중인 임무가 있어 지도를 바꿀 수 없음')

    connection.execute('UPDATE map SET active = 0 WHERE active = 1')
    changed = connection.execute('UPDATE map SET active = 1 WHERE map_id = ?', (map_id,)).rowcount
    if changed != 1:
        raise MapError(f'없는 지도: {map_id}')


def use(connection, map_id):
    """쓰는 지도를 고른다."""
    connection.execute('BEGIN IMMEDIATE')
    try:
        _use(connection, map_id)
        connection.execute('COMMIT')
    except BaseException:
        connection.execute('ROLLBACK')
        raise


def load_active(connection):
    """지금 쓰는 지도 한 줄을 읽는다. 없거나 깨졌으면 MapError"""
    row = connection.execute('SELECT * FROM map WHERE active = 1').fetchone()
    if row is None:
        raise MapError('사용 중인 지도가 없음')
    # 넣을 때 적어 둔 해시와 비교해 그림이 바뀌지 않았는지 본다
    if hashlib.sha256(row['image']).hexdigest() != row['sha256']:
        raise MapError(f"지도가 깨짐: {row['map_id']}")
    if pgm_size(row['image']) != (row['width'], row['height']):
        raise MapError('지도 크기가 기록과 다름')
    return row


def export(row, folder):
    """map_server가 읽을 파일(pgm, yaml)로 쓴다. yaml의 경로를 돌려준다."""
    os.makedirs(folder, exist_ok=True)
    name = row['sha256'][:16]
    info = dict(image=name + '.pgm', mode=row['mode'], resolution=row['resolution'],
                origin=[row['origin_x'], row['origin_y'], row['origin_yaw']], negate=row['negate'],
                occupied_thresh=row['occupied_thresh'], free_thresh=row['free_thresh'])
    text = yaml.safe_dump(info).encode()

    image_path = os.path.join(folder, name + '.pgm')
    yaml_path = os.path.join(folder, f'{name}_{hashlib.sha256(text).hexdigest()[:8]}.yaml')
    for path, data in ((image_path, row['image']), (yaml_path, text)):
        # 임시 파일에 다 쓴 뒤 이름을 바꾼다. 반쯤 쓰인 파일이 읽히지 않는다
        handle, temporary = tempfile.mkstemp(dir=folder)
        with os.fdopen(handle, 'wb') as output:
            output.write(data)
        os.replace(temporary, path)
    return yaml_path


def print_maps(connection):
    """등록된 지도를 보여 준다. *는 지금 쓰는 지도"""
    for row in connection.execute('SELECT * FROM map ORDER BY created_at'):
        mark = '*' if row['active'] else ' '
        width_m = row['width'] * row['resolution']
        height_m = row['height'] * row['resolution']
        dock = (row['dock_x'], row['dock_y'], round(math.degrees(row['dock_yaw'])))
        print(mark, row['map_id'], f'{width_m:.1f}×{height_m:.1f} m', f"{len(row['image']) / 1000:.0f} KB", '충전 위치', dock)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('db')
    commands = parser.add_subparsers(dest='cmd', required=True)
    add_parser = commands.add_parser('add')
    add_parser.add_argument('map_id')
    add_parser.add_argument('yaml')
    add_parser.add_argument('--dock', nargs=3, type=float, required=True, metavar=('X', 'Y', 'YAW'))
    add_parser.add_argument('--use', action='store_true')
    commands.add_parser('list')
    commands.add_parser('use').add_argument('map_id')
    commands.add_parser('export').add_argument('folder')
    args = parser.parse_args()

    try:
        connection = connect(args.db, create=args.cmd == 'add')
        if args.cmd == 'add':
            add(connection, args.map_id, args.yaml, args.dock, args.use)
            print('등록함:', args.map_id)
        elif args.cmd == 'use':
            use(connection, args.map_id)
            print('사용:', args.map_id)
        elif args.cmd == 'export':
            print(export(load_active(connection), args.folder))
        else:
            print_maps(connection)
    except (MapError, sqlite3.Error, OSError, KeyError) as error:
        sys.exit(f'실패: {error}')


if __name__ == '__main__':
    main()
