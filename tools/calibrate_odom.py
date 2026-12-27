#!/usr/bin/env python3
"""Odometry kalibrasyon yardımcısı (Hafta 2).

Ölçüm → düzeltme faktörü:

  Düz sürüş:   robot 1.00 m gitmesi gerekirken 0.93 m gittiyse
               r_yeni = r_eski * (0.93 / 1.00)

  Yerinde dönüş: 360° dönmesi gerekirken 342° döndüyse
               b_yeni = b_eski * (360 / 342)

Kullanım:
  python3 tools/calibrate_odom.py linear  --radius 0.0425 --commanded 1.0 --actual 0.93
  python3 tools/calibrate_odom.py angular --baseline 0.26 --commanded 360 --actual 342
"""
import argparse


def main() -> None:
    parser = argparse.ArgumentParser(description="Odometry kalibrasyon hesabı")
    parser.add_argument("mode", choices=["linear", "angular"])
    parser.add_argument("--radius", type=float, default=0.0425,
                        help="Mevcut tekerlek yarıçapı (m) — linear mod")
    parser.add_argument("--baseline", type=float, default=0.26,
                        help="Mevcut tekerlekler arası mesafe (m) — angular mod")
    parser.add_argument("--commanded", type=float, required=True,
                        help="Beklenen/komut edilen değer (m veya derece)")
    parser.add_argument("--actual", type=float, required=True,
                        help="Ölçülen gerçek değer (m veya derece)")
    args = parser.parse_args()

    if args.actual <= 0 or args.commanded <= 0:
        raise SystemExit("Değerler pozitif olmalı")

    if args.mode == "linear":
        factor = args.actual / args.commanded
        new_value = args.radius * factor
        print(f"Ölçek faktörü     : {factor:.4f}")
        print(f"r_yeni            : {new_value:.5f} m  (eski: {args.radius})")
        print(f"→ config.h: WHEEL_RADIUS_M = {new_value:.5f}f")
    else:
        factor = args.commanded / args.actual
        new_value = args.baseline * factor
        print(f"Ölçek faktörü     : {factor:.4f}")
        print(f"b_yeni            : {new_value:.5f} m  (eski: {args.baseline})")
        print(f"→ config.h: WHEEL_SEPARATION_M = {new_value:.5f}f")
        print()
        print("Not: dönüş ölçümünü iki yönde de yap (saat yönü / tersi),")
        print("     ortalamasını kullan; fark büyükse tekerlek kayması vardır.")


if __name__ == "__main__":
    main()
