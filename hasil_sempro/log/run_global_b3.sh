set -e
for s in 0 1 2; do python -u -m scripts.run_global --g5 --method B3 --seed $s --out hasil_sempro/global; done
