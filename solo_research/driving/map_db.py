"""지도를 DB에 넣고 꺼낸다. ROS 없이 동작한다.
  등록   python3 map_db.py ant.db add <map_id> <map.yaml> --dock X Y YAW [--use]
  목록   python3 map_db.py ant.db list
  선택   python3 map_db.py ant.db use <map_id>
  꺼내기 python3 map_db.py ant.db export <폴더>"""
import argparse, hashlib, math, os, sqlite3, sys, tempfile, time
import yaml
SCHEMA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'data', 'schema.sql')
# 사용자에게 까닭을 보여 줄 오류. 아래에서 "실패: ..."로 나온다
class MapError(Exception): pass

# DB를 연다. 처음이면 data/schema.sql로 표를 만든다
def connect(path, create=False):
    if not create and not os.path.exists(path): raise MapError(f'DB 파일이 없음: {path}')
    new = not os.path.exists(path); c = sqlite3.connect(path, isolation_level=None); c.row_factory = sqlite3.Row
    # 다른 프로그램이 쓰는 중이면 3초까지 기다린다
    c.execute('PRAGMA foreign_keys = ON'); c.execute('PRAGMA busy_timeout = 3000')
    if new: c.execute('PRAGMA journal_mode = WAL'); c.executescript(open(SCHEMA, encoding='utf8').read())
    return c

def pgm_size(b):
    """PGM(P5) 머리글에서 가로, 세로를 읽고 그림이 잘리지 않았는지 확인"""
    tok, i = [], 0
    # PGM 머리글은 P5, 가로, 세로, 255 네 낱말이다. 주석(#)과 빈칸은 건너뛴다
    while len(tok) < 4 and i < len(b):
        if b[i:i+1] == b'#': i = b.find(b'\n', i) + 1 or len(b); continue
        if b[i:i+1].isspace(): i += 1; continue
        j = i
        while j < len(b) and not b[j:j+1].isspace(): j += 1
        tok.append(b[i:j]); i = j
    if len(tok) < 4 or tok[0] != b'P5' or tok[3] != b'255': raise MapError('8비트 PGM(P5) 파일이 아님')
    w, h = int(tok[1]), int(tok[2])
    if len(b) - (i + 1) != w * h: raise MapError('PGM 크기가 머리글과 다름')
    return w, h

# 지도 1장을 넣는다. 그림, 해상도, 원점, 충전독 위치를 함께 둔다
def add(c, map_id, yaml_path, dock, use=False):
    y = yaml.safe_load(open(yaml_path, encoding='utf8')); img = open(os.path.join(os.path.dirname(os.path.abspath(yaml_path)), y['image']), 'rb').read()
    w, h = pgm_size(img); ox, oy, oyaw = map(float, y['origin']); r = float(y['resolution']); x, d, yaw = map(float, dock)
    # 넣기 전에 걸러 낸다. 잘못된 지도로 달리면 벽으로 간다
    if abs(oyaw) > 1e-9: raise MapError('회전된 지도(origin yaw가 0이 아님)는 받지 않음')
    if not (ox <= x < ox + w * r and oy <= d < oy + h * r): raise MapError('충전 위치가 지도 밖')
    # BEGIN ~ COMMIT: 모두 되거나, 하나도 안 되거나
    c.execute('BEGIN IMMEDIATE')
    try:
        c.execute('INSERT INTO map(map_id,created_at,image,sha256,width,height,resolution,origin_x,origin_y,origin_yaw,mode,negate,occupied_thresh,free_thresh,dock_x,dock_y,dock_yaw) VALUES(?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)',
            (map_id, time.time(), img, hashlib.sha256(img).hexdigest(), w, h, r, ox, oy, oyaw, y.get('mode', 'trinary'), int(y['negate']), y['occupied_thresh'], y['free_thresh'], x, d, yaw))
        if use: _use(c, map_id)
        c.execute('COMMIT')
    except BaseException: c.execute('ROLLBACK'); raise

# 쓰는 지도를 바꾼다. 한 번에 한 장만 쓴다
def _use(c, map_id):
    if c.execute('SELECT 1 FROM mission WHERE result IS NULL AND started_at IS NOT NULL').fetchone(): raise MapError('진행 중인 임무가 있어 지도를 바꿀 수 없음')
    c.execute('UPDATE map SET active = 0 WHERE active = 1')
    if c.execute('UPDATE map SET active = 1 WHERE map_id = ?', (map_id,)).rowcount != 1: raise MapError(f'없는 지도: {map_id}')

def use(c, map_id):
    c.execute('BEGIN IMMEDIATE')
    try: _use(c, map_id); c.execute('COMMIT')
    except BaseException: c.execute('ROLLBACK'); raise

def load_active(c):
    """지금 쓰는 지도 1행. 없거나 깨졌으면 MapError"""
    m = c.execute('SELECT * FROM map WHERE active = 1').fetchone()
    if m is None: raise MapError('사용 중인 지도가 없음')
    # 저장한 뒤 그림이 바뀌지 않았는지 지문(sha256)으로 확인한다
    if hashlib.sha256(m['image']).hexdigest() != m['sha256']: raise MapError(f"지도가 깨짐: {m['map_id']}")
    if pgm_size(m['image']) != (m['width'], m['height']): raise MapError('지도 크기가 기록과 다름')
    return m

def export(m, folder):
    """map_server가 읽을 파일로 쓴다. 다 쓴 뒤 이름을 바꾸므로 반쯤 쓰인 파일은 읽히지 않는다"""
    # 파일 이름에 지문을 넣어, 내용이 다른 지도가 같은 이름을 쓰지 않게 한다
    os.makedirs(folder, exist_ok=True); base = m['sha256'][:16]
    meta = dict(image=base + '.pgm', mode=m['mode'], resolution=m['resolution'], origin=[m['origin_x'], m['origin_y'], m['origin_yaw']], negate=m['negate'], occupied_thresh=m['occupied_thresh'], free_thresh=m['free_thresh'])
    text = yaml.safe_dump(meta).encode(); out = os.path.join(folder, f'{base}_{hashlib.sha256(text).hexdigest()[:8]}.yaml')
    for path, data in ((os.path.join(folder, base + '.pgm'), m['image']), (out, text)):
        # 임시 파일에 다 쓴 뒤 이름을 바꾼다
        fd, tmp = tempfile.mkstemp(dir=folder)
        with os.fdopen(fd, 'wb') as f: f.write(data)
        os.replace(tmp, path)
    return out

if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); p.add_argument('db'); s = p.add_subparsers(dest='cmd', required=True)
    a = s.add_parser('add'); a.add_argument('map_id'); a.add_argument('yaml'); a.add_argument('--dock', nargs=3, type=float, required=True, metavar=('X', 'Y', 'YAW')); a.add_argument('--use', action='store_true')
    s.add_parser('list'); s.add_parser('use').add_argument('map_id'); s.add_parser('export').add_argument('folder'); q = p.parse_args()
    try:
        c = connect(q.db, create=q.cmd == 'add')
        if q.cmd == 'add': add(c, q.map_id, q.yaml, q.dock, q.use); print('등록함:', q.map_id)
        elif q.cmd == 'use': use(c, q.map_id); print('사용:', q.map_id)
        elif q.cmd == 'export': print(export(load_active(c), q.folder))
        else:
            for m in c.execute('SELECT * FROM map ORDER BY created_at'): print('*' if m['active'] else ' ', m['map_id'], f"{m['width']*m['resolution']:.1f}×{m['height']*m['resolution']:.1f} m", f"{len(m['image'])/1000:.0f} KB", '충전 위치', (m['dock_x'], m['dock_y'], round(math.degrees(m['dock_yaw']))))
    except (MapError, sqlite3.Error, OSError, KeyError) as e: sys.exit(f'실패: {e}')
