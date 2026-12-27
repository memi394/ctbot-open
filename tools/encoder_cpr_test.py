#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Enkoder CPR / yükselen kenar teşhis testi.

Firmware'in salt-okunur /encoder/counts yayınını okur:
    [sol_x4, sag_x4, sol_A_yukselen, sag_A_yukselen]

Beklenen (1 teker turu):
    x4 toplam sayım   = 836  (11 PPR x 4 kuadratür x 19 redüktör)
    A yükselen kenar  = 209  (11 x 19; mutlak sayım)

Kullanım:
    ros2 run ... yerine: python3 tools/encoder_cpr_test.py --turns 10
    Canlı izleme:        python3 tools/encoder_cpr_test.py --watch

Not: Tahrik tekerleri havada/serb est olmalı; Nav2/teleop kapalı olsun.
"""
import argparse
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray

EXPECT_X4 = 836.0
EXPECT_A = 209.0


class CountsProbe(Node):
    def __init__(self, topic):
        super().__init__('encoder_cpr_test')
        self.last = None
        self.last_t = 0.0
        self.create_subscription(Int32MultiArray, topic, self._cb, 10)

    def _cb(self, msg):
        vals = [int(v) for v in msg.data]
        if len(vals) >= 4:
            self.last = vals[:4]
            self.last_t = time.time()


def wait_fresh(node, after=None, timeout=8.0):
    """after verilmişse ondan sonra gelen ilk mesajı bekler."""
    end = time.time() + timeout
    while time.time() < end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.last is None:
            continue
        if after is None or node.last_t > after:
            return node.last
    return None


def fmt_tuple(vals):
    return ('L_x4=%d  R_x4=%d  L_A↑=%d  R_A↑=%d' % tuple(vals))


def run_watch(node):
    print('İzleniyor (Ctrl-C ile çık)...')
    last_print = 0.0
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.last is not None and time.time() - last_print >= 0.4:
            print(fmt_tuple(node.last), flush=True)
            last_print = time.time()


def run_measure(node, turns):
    print('/encoder/counts bekleniyor...')
    start = wait_fresh(node, timeout=8.0)
    if start is None:
        print('HATA: /encoder/counts gelmiyor.\n'
              'Firmware yüklü mü? micro-ROS agent çalışıyor mu?',
              file=sys.stderr)
        return 2
    print('Başlangıç:', fmt_tuple(start))
    print(f'Şimdi ilgili tekeri {turns:g} tur çevir (ileri yön = +x4).')
    try:
        input('Hazır olunca Enter... ')
    except (EOFError, KeyboardInterrupt):
        print()
        return 130

    mark = time.time()
    end = wait_fresh(node, after=mark, timeout=4.0)
    if end is None:
        print('HATA: Enter sonrası taze veri gelmedi.', file=sys.stderr)
        return 2

    d = [end[i] - start[i] for i in range(4)]
    print('Bitiş:    ', fmt_tuple(end))
    print('Fark:     ', fmt_tuple(d))
    print()
    for name, idx in (('Sol', 0), ('Sağ', 1)):
        dx4 = d[idx]
        da = d[2 + idx]
        if abs(dx4) < 2 and abs(da) < 1:
            print(f'{name}: hareket yok (Δx4={dx4:+d}, ΔA↑={da:+d})')
            continue
        x4_turn = dx4 / turns
        a_turn = da / turns
        ratio = (dx4 / da) if da != 0 else float('nan')
        turns_a = da / EXPECT_A
        print(f'{name}: Δx4={dx4:+d}  ΔA↑={da:+d}')
        print(f'     x4/tur  = {x4_turn:+.1f}  (beklenen ±{EXPECT_X4:.0f})')
        print(f'     A↑/tur  = {a_turn:+.1f}  (beklenen {EXPECT_A:.0f}, mutlak)')
        print(f'     x4/A↑   = {ratio:+.3f}  (beklenen ±4.000; işaret yönü)')
        print(f'     A↑ sayımına göre çevrilen tur ≈ {turns_a:.2f}')
    print('\nSağlıklı sonuç: x4/tur ≈ 836, A↑/tur ≈ 209, x4/A↑ ≈ ±4')
    return 0


def main():
    ap = argparse.ArgumentParser(description='Enkoder CPR teşhis testi')
    ap.add_argument('--turns', type=float, default=10.0,
                    help='Çevrilecek teker turu (varsayılan 10)')
    ap.add_argument('--topic', default='/encoder/counts')
    ap.add_argument('--watch', action='store_true',
                    help='Ham sayımları sürekli yazdır')
    args, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = CountsProbe(args.topic)
    try:
        if args.watch:
            run_watch(node)
            return 0
        return run_measure(node, args.turns)
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
