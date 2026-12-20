set -e
python -u -m scripts.run_global --g5 --method B0 --seed 0 --out hasil_sempro/global
for s in 0 1 2; do python -u -m scripts.run_global --g5 --method P --seed $s --out hasil_sempro/global; done
