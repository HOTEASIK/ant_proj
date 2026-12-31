"""gallery.py 시험: 시간 막대와 페이지."""
import numpy as np

from gallery import page, spans


def test_spans_mark_wrong_position_shown_as_visible():
    xy = np.zeros((6, 2)); W = np.zeros((6, 2)); xy[2:4, 0] = 0.9
    assert spans(['VISIBLE'] * 4 + ['OCCLUDED', 'UNSURE'], xy, W) == [['ok', 0, 2], ['bad', 2, 4], ['hid', 4, 5], ['ask', 5, 6]]


def test_page_lists_every_video_and_puts_failures_in_the_filter():
    m = dict(scene='block', seed=4, found=97.9, wrong=1, other_s=0.0, unsure_s=0.0, hidden_s=0.0, n=160, spans=[['ok', 0, 160]], file='block_4.mp4', poster='block_4.jpg', note='')
    h = page([m, dict(m, scene='low-cross', seed=5, file='low-cross_5.mp4', wrong=0)])
    assert 'block_4.mp4' in h and 'low-cross_5.mp4' in h and h.count('data-bad="1"') == 1 and h.count('data-room="아래쪽"') == 1


def test_only_three_person_recordings_are_shown():
    from gallery import people
    assert people(dict(looks=dict(worker='orange', cart='cart', a='green', b='female'))) == 3
    assert people(dict(looks=dict(worker='orange', a='purple'))) == 2


def test_every_scene_has_a_plain_description():
    from gallery import DETAIL
    from scenes import SCENES
    assert set(DETAIL) == set(SCENES)
    m = dict(scene='low-cross', seed=5, found=97.9, wrong=0, other_s=0.0, unsure_s=0.0, hidden_s=0.0, n=160, spans=[['ok', 0, 160]], file='a.mp4', poster='a.jpg', note='')
    assert DETAIL['cross'] in page([m]) and '아래쪽 방' in page([m])
