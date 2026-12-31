#!/usr/bin/env python3
"""녹화를 모두 영상으로 만들고, 브라우저에서 골라 보는 페이지를 만든다.
사용: ~/YOLO/.venv/bin/python gallery.py <녹화 폴더> [--jobs 3]   →  results/영상/index.html
추적기 코드가 그대로면 이미 만든 영상은 건너뛴다. 채점과 그림은 evaluate.py의 것을 그대로 쓴다."""
import os
os.environ.setdefault('OMP_NUM_THREADS', '1')
import argparse, hashlib, html, json, subprocess, sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np

import evaluate as ev
from scenes import SCENES, visible_fraction

HERE = Path(__file__).parent; OUT = HERE / 'results/영상'
# 이 세 파일은 주석만 바뀌어도 값이 달라져, 다음 실행에서 모든 영상을 다시 만든다
CODE = hashlib.md5(b''.join((HERE / f).read_bytes() for f in ('person_tracker.py', 'evaluate.py', 'gallery.py'))).hexdigest()
PEOPLE = 3              # 사용자 기준: 작업자 1명 + 다른 사람 2명. 사람 수가 다른 옛 녹화는 페이지에 넣지 않는다
KIND = {'ok': ('맞는 위치', '#2f8f4e'), 'bad': ('틀린 위치를 "보임"으로 냄', '#c62f2f'), 'hid': ('가려짐', '#d98a14'), 'ask': ('확인 필요', '#7b6bb0')}

DETAIL = {               # 페이지에 넣는 쉬운 설명: 무슨 상황인지, 무엇을 보면 되는지
    'clear': '작업자가 혼자 걸어가고 다른 두 사람은 멀리 있습니다. 가림이 없을 때의 기본 확인입니다.',
    'cross': '작업자는 서 있고, 두 사람이 차례로 그 앞을 지나갑니다. 겹쳤다가 떨어질 때 주황 점이 지나가는 사람을 따라가면 실패입니다.',
    'walk': '작업자와 다른 두 사람이 서로 반대로 걸으며 엇갈립니다. 엇갈린 뒤에도 원래 작업자를 따라가야 합니다.',
    'block': '한 사람이 작업자 바로 앞에 와서 6초 동안 서 있다가 비킵니다. 서 있는 사람을 작업자로 착각하면 실패입니다.',
    'move': '다른 사람에게 가려진 사이에 작업자가 옆으로 옮겨 갑니다. 옮겨 간 자리에서 다시 찾아야 합니다.',
    'room': '작업자가 위쪽 방에서 통로를 지나 아래쪽 방으로 갑니다. 1번 웹캠에서 2번 웹캠으로 이어져야 합니다.',
    'crate': '상자 뒤에 서서 작업자의 발만 안 보입니다. 위치가 뒤로 튀지 않아야 합니다.',
    'crowd': '세 사람이 모두 방 안을 걷다 서다 하며 서로 여러 번 겹칩니다. 끝까지 같은 작업자를 따라가야 합니다.',
    'similar': '작업자와 같은 옷을 입은 사람이 앞을 지나갑니다. 구분할 수 없으면 "확인 필요"가 되는 것이 맞는 동작입니다.',
    'decoy': '작업자가 카트에 완전히 가려진 사이 다른 사람이 나타납니다. 새로 나타난 사람을 작업자로 착각하면 실패입니다.',
    'long': '카트에 13초 동안 완전히 가려집니다. 10초가 지나면 "확인 필요"가 되고, 21초에 표식을 읽은 것으로 쳐서 다시 찾습니다.',
    'up': '작업자가 아래쪽 방에서 위쪽 방으로 갑니다. 2번 웹캠에서 1번 웹캠으로 이어져야 합니다.',
    'round': '작업자가 아래쪽 방에 갔다가 위쪽 방으로 돌아옵니다. 두 번 모두 이어져야 합니다.',
    'swap': '통로에서 반대로 가는 사람과 엇갈립니다. 서로 뒤바뀌면 실패입니다.',
    'follow': '작업자가 다른 방으로 갈 때 한 사람이 바로 뒤를 따라 걷습니다. 뒷사람이 작업자를 가려도 앞의 작업자를 따라가야 합니다.',
    'blind': '통로를 넘는 동안 두 웹캠 모두에서 작업자가 안 보입니다. 넘어간 방에서 다시 찾아야 합니다.',
    'twin': '넘어간 방에 작업자와 같은 옷을 입은 사람이 있습니다. 그 사람으로 바뀌면 실패입니다.'}


def spans(state, xy, W):
    """프레임마다 맞음/틀림/가려짐/확인 필요를 정하고, 이어진 것끼리 [종류, 시작, 끝]으로 묶는다."""
    out = []
    for i, s in enumerate(state):
        k = {'OCCLUDED': 'hid', 'UNSURE': 'ask'}.get(s) or ('ok' if np.linalg.norm(xy[i] - W[i]) < 0.5 else 'bad')
        if out and out[-1][0] == k: out[-1][2] = i + 1
        else: out.append([k, i, i + 1])
    return out


# 카트를 뺀 사람 수
def people(truth):
    return sum(look != 'cart' for look in truth['looks'].values())


# 녹화 하나를 영상, 대표 그림, 요약(json)으로 만든다
def render(d, stem=None, note='', code=CODE):
    cv2.setNumThreads(1); d = Path(d); stem = stem or d.name; meta = OUT / f'{stem}.json'
    if meta.exists() and json.loads(meta.read_text())['code'] == code and (OUT / f'{stem}.mp4').exists():
        return stem + ' 그대로'
    truth = json.loads((d / 'truth.json').read_text()); cams = ev.Camera.from_sdf(d / 'world.sdf'); rows, _ = ev.detect(d, cams, truth, ev.WEIGHTS); F = truth['frames']
    W = np.array([f['people']['worker'][:2] for f in F]); O = [np.array([f['people'][n][:2] for f in F]) for n in F[0]['people'] if n not in ('worker', 'cart')]
    vis = np.array([max(visible_fraction(c, 'worker', {n: p[:2] for n, p in f['people'].items()}, truth['boxes']) for c in cams) for f in F])
    state, xy, out, _ = ev.ours(cams, truth, rows); xy = np.array(xy); r = ev.score(np.array([f['t'] for f in F]), state, xy, W, O, vis)
    raw, mp4 = OUT / f'.{stem}_raw.mp4', OUT / f'{stem}.mp4'; ev.video(d, cams, truth, out, vis, raw)
    subprocess.run(['ffmpeg', '-y', '-v', 'error', '-i', raw, '-c:v', 'libx264', '-threads', '2', '-crf', '23', '-g', '10', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', mp4], check=True); raw.unlink()      # 브라우저에서 재생되는 형식
    sp = spans(state, xy, W); bad = [s for s in sp if s[0] == 'bad']; i = max(bad, key=lambda s: s[2] - s[1])[1] if bad else int(vis[10:].argmin()) + 10
    v = cv2.VideoCapture(str(mp4)); v.set(cv2.CAP_PROP_POS_FRAMES, i); cv2.imencode('.jpg', v.read()[1])[1].tofile(OUT / f'{stem}.jpg')
    meta.write_text(json.dumps(dict(code=code, scene=truth['scene'], seed=truth['seed'], n=len(F), spans=sp, file=mp4.name, poster=f'{stem}.jpg', note=note, **{k: float(r[k]) for k in ('found', 'wrong', 'other_s', 'unsure_s', 'hidden_s')}), ensure_ascii=False))
    return stem


# 요약을 모아 보기 페이지를 만든다. 장면 순서는 scenes.py를 따른다
def page(metas):
    order = list(SCENES); base = lambda m: m['scene'].removeprefix('low-'); e = html.escape
    metas = sorted(metas, key=lambda m: (m['scene'].startswith('low-'), order.index(base(m)), m['seed'], not m['note'])); body = ''; last = None
    for m in metas:
        room = '아래쪽' if m['scene'].startswith('low-') else '위쪽'
        if m['scene'] != last:
            body += ('</div></section>' if last else '') + f'<section><h2>{e(SCENES[base(m)])} <small>{e(m["scene"])} · {room} 방</small></h2><p class="what">{e(DETAIL[base(m)], quote=False)}</p><div class="grid">'; last = m['scene']
        bar = ''.join(f'<i style="left:{100 * a / m["n"]:.2f}%;width:{100 * (b - a) / m["n"]:.2f}%;background:{KIND[k][1]}" title="{a / 10:.1f}~{b / 10:.1f}초 {e(KIND[k][0])}"></i>' for k, a, b in m['spans'])
        shown_bad = sum(b - a for k, a, b in m['spans'] if k == 'bad') / 10
        facts = f'맞힌 시간 {m["found"]:.0f}%' + (f' · 확인 필요 {m["unsure_s"]:.1f}초' if m['unsure_s'] else '') + (f' · <b>틀린 위치 {shown_bad:.1f}초</b>' if shown_bad else '')
        body += (f'<article data-room="{room}" data-bad="{int(m["wrong"] > 0)}" data-ask="{int(m["unsure_s"] > 0)}"><video controls muted playsinline preload="none" poster="{e(m["poster"])}" src="{e(m["file"])}"></video>'
                 f'<div class="bar" data-s="{m["n"] / 10}">{bar}<u></u></div><p><strong>{e(m["scene"])}_{m["seed"]}</strong> {e(m["note"])}<br>{facts}</p></article>')
    key = ''.join(f'<span><i style="background:{c}"></i>{e(t)}</span>' for t, c in KIND.values())
    return TEMPLATE.replace('@KEY@', key).replace('@BODY@', body + '</div></section>').replace('@N@', str(len(metas)))


TEMPLATE = '''<!DOCTYPE html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>가림 시험 영상</title><style>
:root{color-scheme:light dark;--bg:light-dark(#f6f7f5,#17191a);--card:light-dark(#fff,#212425);--fg:light-dark(#1d2321,#e8ebe9);--mut:light-dark(#5b6562,#a0aaa6);--line:light-dark(#d8dcd9,#383d3e)}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--fg);font:16px/1.55 "NanumGothic","Noto Sans KR",sans-serif}main,header{max-width:1500px;margin:auto;padding:0 20px}
header{padding-top:24px}h1{font-size:26px;margin:0 0 6px}header p{margin:4px 0;color:var(--mut);max-width:80ch}h2{font-size:19px;margin:32px 0 10px}p.what{margin:-4px 0 12px;max-width:85ch}small{color:var(--mut);font-weight:400;font-size:14px}
nav{position:sticky;top:0;z-index:2;background:var(--bg);border-bottom:1px solid var(--line);padding:10px 20px;display:flex;flex-wrap:wrap;gap:8px 18px;align-items:center;justify-content:center;font-size:14px}
button,select{font:inherit;color:inherit;background:var(--card);border:1px solid var(--line);border-radius:6px;padding:5px 11px;cursor:pointer}button[aria-pressed=true]{background:var(--fg);color:var(--bg)}
nav span i{display:inline-block;width:12px;height:12px;border-radius:2px;margin-right:5px;vertical-align:-1px}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(min(100%,430px),1fr));gap:16px}article{background:var(--card);border:1px solid var(--line);border-radius:8px;overflow:hidden}article p{margin:8px 12px 12px;font-size:14px}
video{display:block;width:100%;aspect-ratio:8/5;background:#fff}.bar{position:relative;height:16px;cursor:pointer;background:var(--line)}.bar i{position:absolute;top:0;bottom:0}.bar u{position:absolute;top:-2px;bottom:-2px;width:3px;margin-left:-1px;background:var(--fg);left:0}[hidden]{display:none!important}
</style></head><body><header><h1>웹캠 작업자 추적: 가림 시험 영상 @N@개 (사람 3명)</h1><p>왼쪽은 웹캠 두 대, 오른쪽은 지도입니다. 지도의 초록 점이 실제 작업자, 주황 점이 추적 결과이고 큰 원은 작업자가 있을 수 있는 범위입니다.</p><p>영상 아래 색 막대를 누르면 그 순간으로 이동합니다. 모두 시뮬레이션이며 실물 웹캠 결과가 아닙니다.</p></header>
<nav><div><button data-f="all" aria-pressed="true">전체</button> <button data-f="bad">착각한 영상</button> <button data-f="ask">확인 필요가 나온 영상</button> <button data-f="위쪽">위쪽 방</button> <button data-f="아래쪽">아래쪽 방</button></div><label>속도 <select><option>0.5</option><option selected>1</option><option>2</option><option>4</option></select></label>@KEY@</nav><main><p id="none" hidden>해당하는 영상이 없습니다.</p>@BODY@</main><script>
const $=(s,r=document)=>[...r.querySelectorAll(s)],sp=$('select')[0];
$('button').forEach(b=>b.onclick=()=>{$('button').forEach(x=>x.setAttribute('aria-pressed',x===b));const f=b.dataset.f;let n=0;$('article').forEach(a=>{const ok=f=='all'||f=='bad'&&a.dataset.bad=='1'||f=='ask'&&a.dataset.ask=='1'||a.dataset.room==f;a.hidden=!ok;n+=ok;if(!ok)$('video',a)[0].pause()});$('section').forEach(s=>s.hidden=!$('article:not([hidden])',s).length);$('#none')[0].hidden=n>0});
sp.onchange=()=>$('video').forEach(v=>v.playbackRate=+sp.value);
$('article').forEach(a=>{const v=$('video',a)[0],b=$('.bar',a)[0],u=$('u',b)[0];v.onplay=()=>{v.playbackRate=+sp.value;$('video').forEach(o=>o!==v&&o.pause())};v.ontimeupdate=()=>u.style.left=100*v.currentTime/b.dataset.s+'%';
b.onclick=e=>{const r=b.getBoundingClientRect(),t=(e.clientX-r.left)/r.width*b.dataset.s,go=()=>{v.currentTime=t;v.play()};v.readyState?go():(v.onloadedmetadata=()=>{v.onloadedmetadata=null;go()},v.load())}});
</script></body></html>'''


if __name__ == '__main__':
    a = argparse.ArgumentParser(); a.add_argument('rec', type=Path); a.add_argument('--jobs', type=int, default=3); a = a.parse_args(); OUT.mkdir(parents=True, exist_ok=True)
    todo = sorted(p.parent for p in a.rec.glob('*/truth.json') if people(json.loads(p.read_text())) == PEOPLE)
    with ProcessPoolExecutor(a.jobs) as ex:
        for s in ex.map(render, todo): print(s, flush=True)
    metas = [json.loads(p.read_text()) for p in (OUT / f'{d.name}.json' for d in todo)]
    (OUT / 'index.html').write_text(page(metas)); print(len(metas), '개 →', OUT / 'index.html')
