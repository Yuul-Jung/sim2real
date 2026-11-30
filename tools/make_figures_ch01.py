"""1장 그림(SVG) 생성기 — figures/ch01_*.svg

그림 원본은 이 스크립트다. 글자·좌표를 고친 뒤 다시 실행하면 SVG가 새로 만들어진다.
색: 글자 #15171C, 보라 #4635B1, 청록 #1F7A8C, 노랑 #FFD24A, 선 #9AA0A8
"""
from svgkit import *  # noqa: F401,F403

RED, RSOFT = '#D1495B', '#FBE7EA'


# ── 그림 1-1. 심투리얼 테크트리 ───────────────────────────────────────
def fig_techtree():
    W, H = 900, 470
    b = [text(450, 30, '심투리얼(Sim-to-Real) 테크트리 — 5단계 12장', 17, 700)]
    lanes = [
        ('1 바탕', GRAY, INK, [('01', '심투리얼 개요'), ('02', '로봇 모델'), ('03', '센서·모터 모델')]),
        ('2 시뮬레이터 제어', TSOFT, TEAL, [('04', 'PID 라인트레이싱'), ('05', 'PyBullet 교차 검증')]),
        ('3 갭 줄이기', SOFT, PUR, [('06', '갭 측정'), ('07', '시스템 식별'), ('08', '도메인 랜덤화')]),
        ('4 학습 정책', SOFT, PUR, [('09', '정책 학습(CEM)'), ('10', '랜덤화 정책 전이')]),
        ('5 실기 이식', '#FFF6D6', INK, [('11', '갭을 줄이는 구조'), ('12', 'MCU 배포·실기 절차')]),
    ]
    y = 58
    for i, (name, fill, stroke, chs) in enumerate(lanes):
        b.append(box(16, y, 170, 66, fill=fill, stroke=stroke, sw=2))
        b.append(text(101, y + 39, name, 14, 700, stroke))
        x = 214
        for j, (no, t) in enumerate(chs):
            b.append(box(x, y + 8, 200, 50, fill='#FFFFFF', stroke=stroke, sw=1.5))
            b.append(text(x + 14, y + 39, no, 14, 700, PUR, 'start', mono=True))
            b.append(text(x + 44, y + 39, t, 13.5, 500, INK, 'start'))
            if j < len(chs) - 1:
                b.append(arrow(x + 202, y + 33, x + 226, y + 33))
            x += 228
        if i < len(lanes) - 1:
            b.append(arrow(101, y + 68, 101, y + 80))
        y += 82
    svg('ch01_techtree', W, H, '심투리얼 테크트리',
        '바탕, 시뮬레이터 제어, 갭 줄이기, 학습 정책, 실기 이식의 다섯 단계와 각 단계의 장', ''.join(b))


# ── 그림 1-2. 심투리얼 순환 ──────────────────────────────────────────
def fig_loop():
    W, H = 860, 300
    b = [text(430, 28, '심투리얼의 기본 순환 — 시뮬레이터에서 만들고, 실기에서 재고, 차이로 시뮬레이터를 고친다', 15, 600)]
    items = [(30, '시뮬레이터', ['MuJoCo · PyBullet', '로봇·센서·모터 모델'], SOFT, PUR),
             (250, '제어기·정책', ['PID · 학습 정책', '시뮬레이터에서 튜닝'], TSOFT, TEAL),
             (470, '실기(가상 실기)', ['같은 코드 실행', '엔코더·센서 기록'], RSOFT, RED),
             (690, '갭 측정', ['같은 실험의 차이', '지표로 숫자화'], '#FFF6D6', INK)]
    for x, t, subs, f, s in items:
        b.append(box(x, 62, 150, 96, fill=f, stroke=s, sw=2))
        b.append(text(x + 75, 92, t, 15, 700, s))
        b.append(text(x + 75, 118, subs[0], 12.5, 400))
        b.append(text(x + 75, 140, subs[1], 12.5, 400))
    for x in (182, 402, 622):
        b.append(arrow(x, 110, x + 66, 110))
    # 되돌아오는 화살표
    b.append(f'<path d="M765 160 L765 230 L105 230 L105 162" fill="none" stroke="{PUR}" stroke-width="1.8" marker-end="url(#ah)"/>')
    labels = ['시스템 식별(7장): 값을 맞춘다', '도메인 랜덤화(8·10장): 범위로 덮는다', '구조 설계(11장): 차이를 덜 보게 한다']
    for i, s in enumerate(labels):
        b.append(text(180 + i * 250, 254, s, 12.5, 600, PUR, 'start' if False else 'middle'))
    b.append(text(430, 284, '갭이 충분히 작아지면 → 12장: MCU 코드로 옮겨 실제 로봇에서 확인', 13, 600, INK))
    svg('ch01_loop', W, H, '심투리얼 순환',
        '시뮬레이터, 제어기, 실기, 갭 측정이 이어지고 갭 측정 결과가 시스템 식별·도메인 랜덤화·구조 설계로 시뮬레이터와 제어기를 고치는 순환', ''.join(b))


if __name__ == '__main__':
    fig_techtree(); fig_loop()
    print('그림 생성: ch01_techtree, ch01_loop')
