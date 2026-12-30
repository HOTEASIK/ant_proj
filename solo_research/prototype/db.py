import hashlib, os, secrets, sqlite3, time, world
HERE=os.path.dirname(os.path.abspath(__file__)); PATH=os.path.join(HERE,'data','trial.db')
BOX_KG=0.5   # 적재함 무게 가정값. 실제 값이 정해지면 바꾼다
def connect():
    c=sqlite3.connect(PATH,isolation_level=None,check_same_thread=False); c.row_factory=sqlite3.Row
    c.execute('PRAGMA foreign_keys=ON'); c.execute('PRAGMA busy_timeout=3000'); return c
def hash_pw(p,salt=None): salt=salt or secrets.token_bytes(16); return salt.hex()+':'+hashlib.scrypt(p.encode(),salt=salt,n=2**14,r=8,p=1).hex()
def check_pw(p,h): return secrets.compare_digest(hash_pw(p,bytes.fromhex(h.split(':')[0])),h)
def create():
    os.makedirs(os.path.dirname(PATH),exist_ok=True)
    for x in ('','-wal','-shm'):
        if os.path.exists(PATH+x): os.remove(PATH+x)
    c=connect(); c.execute('PRAGMA journal_mode=WAL'); c.executescript(open(os.path.join(HERE,'..','data','schema.sql'),encoding='utf8').read())
    c.execute("INSERT INTO config VALUES(1,'NavFn','DWB',0.3,0.5,1.0,'trial')")
    for w,m in (('W101',1),('W102',2)): c.execute('INSERT INTO worker VALUES(?,?)',(w,m))
    c.execute('ATTACH ? AS src',(os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','data','ant.db'),)); c.execute('INSERT INTO map SELECT * FROM src.map WHERE active=1'); c.execute('DETACH src')   # 진짜 지도를 그대로 씀
    for z,(n,(x,y)) in world.ZONES.items(): c.execute("INSERT INTO zone VALUES(?,'mdf_arena',?,?,?,?,?,?,?,?,NULL)",(z,n,x-.7,y-.7,x+.7,y+.7,x,y,0))
    for i in (('BOLT-M12','볼트 M12',.09),('ANCHOR','앵커 세트',.35),('DRILL-BIT','드릴 비트 세트',.8),('GRINDER','핸드 그라인더',2.1),('TAPE','절연 테이프 묶음',.4)): c.execute('INSERT INTO item VALUES(?,?,?,NULL)',i)
    for a,w,r,k in (('101','W101','WORKER',time.time()),('102','W102','WORKER',None),('900',None,'OPERATOR',None)): c.execute('INSERT INTO account VALUES(?,?,?,?,?)',(a,w,r,hash_pw('test1234'),k))
if __name__=='__main__': create()
