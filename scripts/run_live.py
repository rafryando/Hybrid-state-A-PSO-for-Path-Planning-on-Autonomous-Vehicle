"""Buka antarmuka live:  python -m scripts.run_live [--start 45 --goal 23 --method P --seed 1 --auto]"""

if __name__ == "__main__":
    from hapso.ui.live import main      # di sini, bukan di atas: proses perencana tidak perlu memuat tkinter
    main()
