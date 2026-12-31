import sys
from pathlib import Path

# 시험에서 real/과 zone_call/의 코드를 바로 불러오게 한다
sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[1])]
