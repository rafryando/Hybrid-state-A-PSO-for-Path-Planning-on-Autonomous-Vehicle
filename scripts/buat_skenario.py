"""Bangkitkan 470 instans skenario G1-G5 dan L1-L5 (seed tetap) ke data/scenarios/*.json."""
from collections import Counter

from hapso.experiments import scenarios as S

if __name__ == "__main__":
    scs = S.generate()
    S.save(scs)
    for k, v in sorted(Counter((s["group"], s["variation"], s["split"]) for s in scs).items()):
        print(*k, v)
    print("total", len(scs))
