import re, io
p = "지원서_설계방향_초안.md"
s = io.open(p, encoding="utf-8").read()
for a, b in (("0.7° 이내로 중립 복귀합니다(시뮬레이션).", "0.7° 이내로 중립 복귀합니다."),
             ("② 쐐기형·케이블처럼 낮고 불규칙한 물체는 실패했습니다.", "② 쐐기형·케이블 등 낮은 물체는 실패했습니다."),
             ("④ 텐던 원점이 어긋나면 손이 덜 벌어집니다. 기동 시 원점을 보정합니다.", "④ 텐던 원점이 어긋나면 손이 덜 벌어지므로 기동 시 보정합니다."),
             ("소켓 윤활과 복원 장력 여유를 둡니다.", "소켓을 윤활하고 복원 장력에 여유를 둡니다.")):
    assert a in s, a; s = s.replace(a, b)
io.open(p, "w", encoding="utf-8").write(s)
for k, L in {"1": 800, "2": 400, "4": 500, "5": 600, "6": 300}.items():
    t = re.search(f"<!--s{k}-->\n(.*?)\n<!--e{k}-->", s, re.S).group(1)
    print(f"item {k}: {len(t)} / {L}")
    s = s.replace(f"<!--e{k}-->", f"<!--e{k}-->\n\n(공백·줄바꿈 포함 {len(t)}자 / 제한 {L}자)", 1)
io.open(p, "w", encoding="utf-8").write(s)
