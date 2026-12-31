"""places.py 시험: 실물 지도에서 잰 위치"""
import json
import cv2
import numpy as np
import pytest

from places import box_of, check, load, real_db, save_place, save_zone


@pytest.fixture
def f(tmp_path):
    """4 × 8 m 방. 둘레가 벽이고 가운데 y 4 m에 폭 2 m의 칸막이가 있다."""
    im = np.full((160, 80), 254, np.uint8); im[:2] = im[-2:] = 0; im[:, :2] = im[:, -2:] = 0; im[78:82, :40] = 0
    cv2.imwrite(str(tmp_path / 'm.pgm'), im); (tmp_path / 'm.yaml').write_text('image: m.pgm\nresolution: 0.05\norigin: [-1.0, -2.0, 0]\noccupied_thresh: 0.65\nfree_thresh: 0.196\nnegate: 0\n')
    p = tmp_path / 'p.yaml'
    for n, xy in (('적재', (0., 0., 0.)), ('대기', (1., 0., 90.))): save_place(p, tmp_path / 'm.yaml', n, xy)
    save_zone(p, tmp_path / 'm.yaml', '위쪽', (1., 4., 0.)); return p


def test_good_places_have_no_problem(f): assert check(load(f)) == []


def test_missing_place_is_reported(f):
    d = load(f); del d['places']['적재']; assert any('적재' in e for e in check(d))


def test_place_in_or_near_a_wall_is_reported(f):
    d = load(f); d['places']['적재'] = [-.8, 0., 0.]; assert any('벽' in e for e in check(d))
    d['places']['적재'] = [30., 0., 0.]; assert any('지도 밖' in e for e in check(d))


def test_places_of_another_map_are_refused(f, tmp_path):
    (tmp_path / 'n.yaml').write_text((tmp_path / 'm.yaml').read_text())
    with pytest.raises(SystemExit): save_place(f, tmp_path / 'n.yaml', '적재', (0, 0, 0))


def test_changed_map_file_is_reported(f, tmp_path):
    im = cv2.imread(str(tmp_path / 'm.pgm'), -1); im[50, 50] = 0; cv2.imwrite(str(tmp_path / 'm.pgm'), im); assert any('바뀌' in e for e in check(load(f)))


def test_db_uses_the_measured_positions(f):
    save_zone(f, load(f)['map'], '아래쪽', (1., 1., 180.)); db, zones = real_db(load(f)); assert [z.name for z in zones] == ['위쪽', '아래쪽']
    assert zones[1].stop == pytest.approx((1., 1., np.pi)) and db['material_list'][0]['pickup_x'] == 0. and {z['name'] for z in db['zone_list']} == {'위쪽', '아래쪽'}
    assert zones[0].box != zones[1].box and zones[0].box[2] < zones[1].box[0]      # 경계를 안 쟀으면 겹치지 않는 가짜 경계


def test_webcam_needs_real_boxes(f):
    assert any('경계' in e for e in check(load(f), webcam=True)); save_zone(f, load(f)['map'], '위쪽', box=box_of(['2', '6', '0', '3'])); d = load(f); assert check(d, webcam=True) == [] and d['zones']['위쪽']['box'] == [0, 3, 2, 6]


def test_clicking_in_rviz_saves_only_places_the_robot_can_stand(f):
    from places import clicked, wall_distance
    d = load(f); q = d['places']['대기']; near = next((x / 100, q[1], 0.) for x in range(-3000, 3000) if (w := wall_distance(d['map'])(x / 100, q[1])) is not None and w < .1)
    assert '벽' in clicked(f, d['map'], '대기', near) and load(f)['places']['대기'] == q               # 벽에 붙은 자리는 저장하지 않는다
    assert '지도 밖' in clicked(f, d['map'], '대기', (999., 999., 0.))
    assert clicked(f, d['map'], '구역:새 방', q) == '' and load(f)['zones']['새 방']['stop'] == q


def test_zone_from_the_web_goes_to_the_middle_of_the_area():
    from places import from_ui
    a, b = from_ui('_id: ObjectId(‘6b36’)\nname: “적재 구역”\nx1: -3.0\ny1: 1.0\nx2: 1.0\ny2: -2.0\narea_yaw: 0.0\nstop_x: 9\nstop_y: 9\nstop_yaw: 1.5707963\n_id: ObjectId("6b37")\nname: "왼쪽 방"\nx1: -8\ny1: 0\nx2: -4\ny2: -2\narea_yaw: 0\nstop_yaw: 0')
    assert a['name'] == '적재' and a['stop'][:2] == (-1., -.5) and round(a['stop'][2], 3) == 90. and a['off'] > 1          # 중점을 쓰고, UI의 정차 위치와 다르면 알린다
    assert b['name'] == '구역:왼쪽 방' and b['stop'] == (-6., -1., 0.) and b['off'] is None


def test_official_zone_list_replaces_the_temporary_zones(f):
    from places import apply_ui, from_ui
    d = load(f); a, b = d['places']['적재'][:2]; Z = [dict(_id={'$oid': f'6b36{i}'}, name=n, x1=a - 1, y1=b + 1, x2=a + 1, y2=b - 1, area_yaw=0.03, stop_x=a, stop_y=b, stop_yaw=0.) for i, n in enumerate(('적재 구역', '상하차 구역'))]
    apply_ui(f, d['map'], from_ui(json.dumps(Z, ensure_ascii=False))); n = load(f)
    assert list(n['zones']) == ['상하차 구역', '적재 구역'] and n['places']['대기'] == d['places']['대기'] and check(n) == []           # 임시 구역은 빠지고 대기는 남는다. 작업자는 적재 구역에도 있을 수 있다
    db, z = real_db(n); assert [k['_id'] for k in db['zone_list']] == ['6b361', '6b360'] and z[1].stop[:2] == tuple(n['places']['적재'][:2])
    Z[1]['x1'] = Z[1]['x2'] = 999
    with pytest.raises(SystemExit): apply_ui(f, d['map'], from_ui(json.dumps(Z)))
    assert load(f) == n                                                                            # 하나라도 틀리면 아무것도 바꾸지 않는다


def test_webcam_uses_the_area_from_the_web_and_refuses_overlapping_zones(f):
    from places import apply_ui, from_ui
    d = load(f); Z = [dict(id=str(i), mode=m, name=n, x1=.5, y1=y + 1, x2=1.5, y2=y - 1, area_yaw=.0377, stop_yaw=0.) for i, (n, m, y) in enumerate((('가', '밤', 0.), ('나', '밤', 4.), ('다', '낮', 4.)))]
    apply_ui(f, d['map'], from_ui(json.dumps(Z[:2]))); n = load(f); assert check(n, webcam=True) == [] and real_db(n, True)[1][1].box == (.5, 3., 1.5, 5.) and real_db(n)[1][1].box[0] > 999
    apply_ui(f, d['map'], from_ui(json.dumps(Z))); assert check(load(f)) == [] and any('겹침' in e for e in check(load(f), webcam=True))
    n['zones']['가']['area']['yaw'] = .5; assert any('기울' in e for e in check(n, webcam=True))


def test_zone_numbers_do_not_change_when_a_zone_is_added(f):
    from places import apply_ui, from_ui
    m = load(f)['map']; Z = lambda *k: from_ui(json.dumps([dict(name=n, x1=.5, y1=1, x2=1.5, y2=-1) for n in k])); apply_ui(f, m, Z('상하차 구역', '적재 구역')); apply_ui(f, m, Z('2층', '적재 구역', '상하차 구역')); assert list(load(f)['zones']) == ['상하차 구역', '적재 구역', '2층']


def test_only_the_newest_map_of_the_db_is_used(f, tmp_path, monkeypatch):
    import places
    d = load(f); img = [(tmp_path / 'm.pgm').read_bytes()]; info = dict(id='6b34dba5' + '0' * 16, name='새 맵', resolution=.05, origin_x=-1., origin_y=-2., origin_yaw=0., created_at='2026-12-30T19:23:33')
    monkeypatch.setattr(places, 'get', lambda u: img[0] if u.endswith('/file') else json.dumps(info).encode()); (tmp_path / 'maps').mkdir()
    assert places.use_newest(f, d['map'], 'http://s', tmp_path / 'maps')[::2] == (d['map'], False) and load(f) == d and places.on_newest(dict(d, server='http://s')) == ([], [])
    im = cv2.imread(str(tmp_path / 'm.pgm'), -1); im[50, 50] = 0; img[0] = cv2.imencode('.pgm', im)[1].tobytes(); assert places.on_newest(dict(d, server='http://s'))[0]                     # 맵이 바뀌면 출발 준비에서 걸린다
    m, _, changed = places.use_newest(f, d['map'], 'http://s', tmp_path / 'maps'); assert changed and not f.exists() and list(tmp_path.glob('p_옛맵_*.yaml')) and digest_ok(m, img[0])
    monkeypatch.setattr(places, 'get', lambda u: (_ for _ in ()).throw(OSError())); assert not places.on_newest(dict(d, server='http://s'))[0] and places.on_newest(dict(d, server='http://s'))[1]


def digest_ok(m, img):
    import yaml
    from pathlib import Path
    y = yaml.safe_load(Path(m).read_text()); return (Path(m).parent / y['image']).read_bytes() == img and y['origin'][:2] == [-1., -2.]
