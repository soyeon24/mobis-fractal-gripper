import json, collections
c = collections.Counter(); bad = 0; ok = collections.Counter()
for l in open("results/hand_runs.jsonl", encoding="utf-8", errors="replace"):
    try: r = json.loads(l)
    except Exception: bad += 1; continue
    c[r.get("exp")] += 1
    if r.get("exp") == "grasp": ok[bool(r.get("ok"))] += 1
print("hand log:", dict(c), "grasp ok/fail:", dict(ok), "unreadable lines:", bad)
c = collections.Counter(); bad = 0
for l in open("results/reset_runs.jsonl", encoding="utf-8", errors="replace"):
    try: r = json.loads(l)
    except Exception: bad += 1; continue
    c[str(r.get("ok"))] += 1
print("reset log:", dict(c), "unreadable:", bad)
