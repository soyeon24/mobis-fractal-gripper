import re, io
s = io.open("지원서_설계방향_초안.md", encoding="utf-8").read()
s = s.replace("계란 1.5~2.8 N, 전구 1.1~1.6 N, 18회 모두 성공", "프랙탈 패드 기준 계란 1.5~2.8 N, 전구 1.1~1.6 N. 계란·전구 12회 모두 성공")
s = s.replace("3지 55%, 4지 20~45%로 낮음", "3지 35~55%, 4지 20~35%로 낮음")
io.open("지원서_설계방향_초안.md", "w", encoding="utf-8").write(s)
lim = {"1": 800, "2": 400, "4": 500, "5": 600, "6": 300}
for k, L in lim.items():
    t = re.search(f"<!--s{k}-->\n(.*?)\n<!--e{k}-->", s, re.S).group(1)
    print(f"item {k}: {len(t)} chars incl. spaces/newlines (limit {L}), without newlines {len(t.replace(chr(10), ''))}, bytes-ish(no space) {len(re.sub(r'\s', '', t))}")
