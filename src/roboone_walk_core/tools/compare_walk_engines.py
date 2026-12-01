#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""歩行計画の Python / C++ / JS 3 実装の数値照合。

Python 版 (roboone_walk_ref) が仕様の原本。C++ 版と JS 版が同じ指令プロファイルで
同じ軌道を出すことを、tick ごとの最大絶対誤差で確認する。

    動歩行 walk_core     C++ walk_dump         / JS roboone_viz/walkcore.js
    静歩行 static_walk   C++ static_walk_dump  / JS roboone_viz/staticwalk.js

使い方 (ws ルートから):
    python3 src/roboone_walk_core/tools/compare_walk_engines.py                   # 両方
    python3 src/roboone_walk_core/tools/compare_walk_engines.py --engine static   # 静歩行だけ

libm と V8 の exp() の最終ビット差が e^{ωT} で増幅される分を見込み、
許容誤差は 1e-6 m (0.001 mm) とする。

指令は歩幅 [m/歩] (2026-09-26 から)。下の数値は既定の T = 0.60 s で旧速度指令を
換算したもの (旧 0.10 m/s = 0.06 m)。
"""

import argparse
import json
import math
from pathlib import Path
import subprocess
import sys

WS = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(WS / 'src' / 'roboone_walk_ref'))

from roboone_walk_ref.static_walk import StaticGaitParams, StaticWalkEngine  # noqa: E402
from roboone_walk_ref.walk_core import GaitParams, WalkEngine  # noqa: E402

DT = 0.005
TOL = 1e-6
CASES = [(0.06, 0.0), (-0.06, 0.0), (0.0, 0.036), (0.0, -0.036),
         (0.048, 0.03), (0.09, 0.048)]
# 両足支持 (ds_time, sx, sy)。3 実装とも ds_time を持つ (JS は 2026-09-19 に移植)
DS_T_END = 10.0
DS_CASES = [(0.2, 0.06, 0.0), (0.4, 0.06, 0.0), (0.4, -0.06, 0.0), (0.4, 0.0, 0.024),
            (0.4, 0.0, -0.024), (0.4, 0.048, 0.015)]
# 踏み出し補正 (ds_time, sx, sy, push_x, push_y)。t_step 0.35 で回す。t = 2.0 で実機の ξ を
# push だけずらし、ずれ e を ė = ωe で伸ばして (着地の付け直し分は引く) 次の周期の xi_fb に
# 渡す、ゲイン 1 の閉ループ (walk_dump / walkcore.js と同じ)。STEP 以外では e = 0。
# どれも押しを受けきって止まるケース (受けきれない押しは計画ごと発散して照合にならない)
FB_T_STEP = 0.35
FB_CASES = [(0.0, 0.035, 0.0, 0.003, 0.0), (0.0, 0.0, 0.014, 0.0, -0.002),
            (0.05, 0.028, 0.008, -0.002, 0.0015), (0.05, 0.02, 0.0, 0.0015, 0.0015)]
COLS = ['t', 'st', 'ph', 'sup', 'sx', 'sy', 'xix', 'xiy', 'comx', 'comy',
        'zx', 'zy', 'lfx', 'lfy', 'lfz', 'rfx', 'rfy', 'rfz']
# 5, 6 は静歩行だけが使う (C++ の State 列挙・record.py と同じ番号)
STATE_CODE = {'IDLE': 0, 'START': 1, 'STEP': 2, 'STOP': 3, 'ESTOP': 4,
              'SHIFT': 5, 'SWING': 6}

# 静歩行: (sx, sy, 既定値から変える設定)。1 歩に約 2 s かかるので長めに流す
STATIC_T_WALK = 9.5
STATIC_T_END = 20.0
STATIC_CASES = [
    (0.06, 0.0, {}), (-0.06, 0.0, {}), (0.0, 0.024, {}), (0.0, -0.024, {}),
    (0.048, 0.015, {}), (0.09, 0.048, {}),
    (0.06, -0.018, {'com_offset_y': 0.012, 'swing_height': 0.03, 'zmp_tol': 0.008}),
    (-0.036, 0.018, {'com_offset_y': -0.01, 't_swing': 0.5, 'foot_spacing': 0.15}),
]


def run_python(sx, sy, t_walk=4.5, t_end=8.0, engine=None, push=None):
    e = engine or WalkEngine()
    rows = []
    grow = math.exp(e.p.omega * DT)
    err, shift_prev, fb, pushed = [0.0, 0.0], (0.0, 0.0), (0.0, 0.0), False
    for i in range(int(t_end / DT + 0.5)):
        t = i * DT
        on = 0.5 <= t < t_walk
        if push is None:
            o = e.update(sx if on else 0.0, sy if on else 0.0, DT)
        else:
            # walk_dump.cpp の push_x / push_y と同じ閉ループ
            o = e.update(sx if on else 0.0, sy if on else 0.0, DT, xi_fb=fb)
            err = [err[k] * grow - (o.xi_shift[k] - shift_prev[k]) for k in (0, 1)]
            shift_prev = o.xi_shift
            if not pushed and t >= 2.0:
                pushed = True
                err = [err[0] + push[0], err[1] + push[1]]
            if o.state != 'STEP':
                err = [0.0, 0.0]
            fb = (err[0], err[1])
        rows.append([o.t, STATE_CODE[o.state], o.phase, o.support,
                     o.step[0], o.step[1], o.xi[0], o.xi[1], o.com[0], o.com[1],
                     o.zmp[0], o.zmp[1], *o.left_foot, *o.right_foot])
    return rows


def parse_csv(text):
    lines = text.strip().splitlines()
    assert lines[0].split(',') == COLS, f'ヘッダ不一致: {lines[0]}'
    return [[float(v) for v in ln.split(',')] for ln in lines[1:]]


def _find_exe(name):
    for cand in (WS / 'build' / 'roboone_walk_core' / name,
                 WS / 'install' / 'roboone_walk_core' / 'lib' / 'roboone_walk_core' / name):
        if cand.exists():
            return cand
    return None


def run_cpp(sx, sy, exe_name='walk_dump', extra=()):
    exe = _find_exe(exe_name)
    if exe is None:
        return None
    out = subprocess.run([str(exe), str(sx), str(sy), *map(str, extra)],
                         capture_output=True, text=True, check=True)
    return parse_csv(out.stdout)


def run_js(sx, sy, js_name='walkcore.js', extra=()):
    js = WS / 'src' / 'roboone_viz' / 'roboone_viz' / js_name
    if not js.exists():
        return None
    try:
        out = subprocess.run(['node', str(js), str(sx), str(sy), *map(str, extra)],
                             capture_output=True, text=True, check=True)
    except FileNotFoundError:
        return None
    return parse_csv(out.stdout)


def compare(name, ref, got):
    if got is None:
        print(f'  {name}: スキップ (未ビルド or node なし)')
        return True
    assert len(ref) == len(got), f'{name}: 行数 {len(ref)} vs {len(got)}'
    worst = {}
    for a, b in zip(ref, got):
        for c, va, vb in zip(COLS, a, b):
            d = abs(va - vb)
            if d > worst.get(c, (0.0,))[0]:
                worst[c] = (d, a[0])
    bad = {c: w for c, w in worst.items() if w[0] > TOL}
    wmax = max((w[0] for w in worst.values()), default=0.0)
    if bad:
        print(f'  {name}: NG  最大誤差 {wmax:.3e}')
        for c, (d, t) in sorted(bad.items(), key=lambda kv: -kv[1][0])[:5]:
            print(f'    {c}: {d:.3e} @ t={t:.3f}')
        return False
    print(f'  {name}: OK  最大誤差 {wmax:.3e}')
    return True


def check_dynamic():
    ok = True
    print('=== 動歩行 (walk_core) ===')
    for sx, sy in CASES:
        print(f'歩幅 ({sx:+.3f}, {sy:+.3f}):')
        ref = run_python(sx, sy)
        assert all(math.isfinite(v) for row in ref for v in row)
        ok &= compare('C++', ref, run_cpp(sx, sy))
        ok &= compare('JS ', ref, run_js(sx, sy))
    print('--- 両足支持 (ds_time > 0) ---')
    for ds, sx, sy in DS_CASES:
        print(f'ds_time={ds} 歩幅 ({sx:+.3f}, {sy:+.3f}):')
        ref = run_python(sx, sy, t_end=DS_T_END, engine=WalkEngine(GaitParams(ds_time=ds)))
        assert all(math.isfinite(v) for row in ref for v in row)
        extra = (4.5, DS_T_END, DT, f'ds_time={ds}')
        ok &= compare('C++', ref, run_cpp(sx, sy, extra=extra))
        ok &= compare('JS ', ref, run_js(sx, sy, extra=extra))
    print(f'--- 踏み出し補正 (xi_fb の閉ループ。t_step={FB_T_STEP}) ---')
    for ds, sx, sy, px, py in FB_CASES:
        print(f'ds_time={ds} 歩幅 ({sx:+.3f}, {sy:+.3f}) 押し ({px:+.4f}, {py:+.4f}):')
        eng = WalkEngine(GaitParams(ds_time=ds, t_step=FB_T_STEP))
        ref = run_python(sx, sy, t_end=DS_T_END, engine=eng, push=(px, py))
        assert all(math.isfinite(v) for row in ref for v in row)
        assert max(abs(r[6]) for r in ref) < 1.0, '押しを受けきれず計画が発散した (ケースの選び方)'
        extra = (4.5, DS_T_END, DT, f'ds_time={ds}', f't_step={FB_T_STEP}',
                 f'push_x={px}', f'push_y={py}')
        ok &= compare('C++', ref, run_cpp(sx, sy, extra=extra))
        ok &= compare('JS ', ref, run_js(sx, sy, extra=extra))
    return ok


def check_static_defaults():
    """既定値 (params.py) が C++ (StaticGaitParams) と JS (staticDefaultParams) と同じか。

    足裏の寸法のように軌道に出ない値は、軌道の照合では食い違いに気付けない。
    """
    ref = {k: (list(v) if isinstance(v, (list, tuple)) else [v])
           for k, v in StaticGaitParams().to_dict().items()}
    ok = True
    exe = _find_exe('static_walk_dump')
    got = {}
    if exe is not None:
        out = subprocess.run([str(exe), '--params'], capture_output=True, text=True, check=True)
        got['C++'] = {k: [float(x) for x in v.split(',')]
                      for k, v in (line.split('=', 1) for line in out.stdout.split())}
    js = WS / 'src' / 'roboone_viz' / 'roboone_viz' / 'staticwalk.js'
    try:
        out = subprocess.run(
            ['node', '-e', f'console.log(JSON.stringify(require({json.dumps(str(js))})'
                           '.staticDefaultParams()))'],
            capture_output=True, text=True, check=True)
        got['JS '] = {k: (v if isinstance(v, list) else [v])
                      for k, v in json.loads(out.stdout).items()}
    except FileNotFoundError:
        pass
    for name in ('C++', 'JS '):
        if name not in got:
            print(f'  既定値 {name}: スキップ (未ビルド or node なし)')
            continue
        bad = sorted(k for k in set(ref) | set(got[name])
                     if k not in ref or k not in got[name] or ref[k] != got[name][k])
        if bad:
            ok = False
            print(f'  既定値 {name}: NG  ' +
                  ', '.join(f'{k} (原本 {ref.get(k)} / {got[name].get(k)})' for k in bad))
        else:
            print(f'  既定値 {name}: OK  ({len(ref)} 項目)')
    return ok


def check_static():
    ok = True
    print('=== 静歩行 (static_walk) ===')
    ok &= check_static_defaults()
    for sx, sy, over in STATIC_CASES:
        print(f'歩幅 ({sx:+.3f}, {sy:+.3f})' + (f' {over}' if over else '') + ':')
        eng = StaticWalkEngine(StaticGaitParams(**over))
        ref = run_python(sx, sy, STATIC_T_WALK, STATIC_T_END, eng)
        assert all(math.isfinite(v) for row in ref for v in row)
        prof = (STATIC_T_WALK, STATIC_T_END, DT)
        ok &= compare('C++', ref, run_cpp(
            sx, sy, 'static_walk_dump', (*prof, *(f'{k}={v}' for k, v in over.items()))))
        ok &= compare('JS ', ref, run_js(
            sx, sy, 'staticwalk.js', (*prof, json.dumps(over))))
    return ok


def main(argv=None):
    ap = argparse.ArgumentParser(description='歩行計画の 3 実装の数値照合')
    ap.add_argument('--engine', choices=('all', 'dynamic', 'static'), default='all')
    args = ap.parse_args(argv)
    ok = True
    if args.engine in ('all', 'dynamic'):
        ok &= check_dynamic()
    if args.engine in ('all', 'static'):
        ok &= check_static()
    print('照合: ' + ('全て一致' if ok else '不一致あり'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
