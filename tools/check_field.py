"""Offline geometric check only. No serial, Bluetooth or motor interfaces.
Axes: origin at top left of the supplied plan, +u right, +v down. Units mm.
"""
from argparse import ArgumentParser
from itertools import product
from math import hypot

SIZE, LENGTH, WIDTH, GRIP = 2400., 275., 250., 205.
RADIUS = hypot(LENGTH, WIDTH) / 2


def gap(a, b, c, d):
    return max(a-d, c-b, 0.)


def clearance(p, q, yellow):
    u, v, h = p
    x, y, k = q
    turning = h != k
    if turning:
        assert (x, y) == (u, v), 'turn only after stopping'
    assert u == x or v == y, 'no diagonal corner cuts'
    a, b = (WIDTH/2, LENGTH/2) if h in 'NS' else (LENGTH/2, WIDTH/2)
    if turning:
        a, b = 0., 0.
    l, r, t, bottom = min(u,x)-a, max(u,x)+a, min(v,y)-b, max(v,y)+b
    edge = min(l, SIZE-r, t, SIZE-bottom)
    dist = min(hypot(gap(l,r,i,i+450), gap(t,bottom,j,j+450)) for i,j in yellow)
    subtract = RADIUS if turning else 0
    return edge-subtract, dist-subtract


def plan(start, code, cx, cy, qr, raw, lead, via_cross=False):
    """Only check the folded hull. Stop, deploy and retract at each work point."""
    assert start in (1, 2)
    order1, proc1, order2, proc2 = code.split('+')
    if any(sorted(s)!=list('123') for s in (order1,proc1,order2,proc2)):
        raise ValueError('expected four permutations of 123')
    stack = ''.join(dict(zip(order1,proc1))[c] for c in order2)
    route = []
    h = 'S' if start==1 else 'N'
    def add(x,y,facing,op=''):
        if not route or (x,y,facing)!=route[-1][:3] or op:
            route.append((x,y,facing,op))

    add(2225,162.5 if start==1 else 2237.5,h,'start')
    add(2225,qr,h)
    add(2175,qr,h)
    add(2175,qr,'N','scan')
    add(2175,260,'N')
    add(2175,260,'W')

    for batch, proc, store in [(1,proc1,proc1),(2,proc2,stack)]:
        # Front offset is measured from the wheel centre to the gripper axis.
        add(raw+lead,260,'W')
        add(raw+lead,GRIP+75.85,'W',f'raw batch {batch}')
        if via_cross:
            # Centre laterally before moving inward. At the extreme board offsets
            # a 330 mm approach before centring would touch a yellow corner.
            add(cx,GRIP+75.85,'W')
            add(cx,330,'W')
            add(cx,330,'S')
            add(cx,2070,'S')
            add(cx,2070,'E')
            add(cx,SIZE-75-GRIP,'E')
        else:
            add(raw+lead,260,'W')
            add(260,260,'W')
            add(260,260,'S')
            add(260,2120,'S')
            add(260,2120,'E')
        for verb in ('put','pick'):
            for n in proc:
                add(1200+(2-int(n))*150-lead,SIZE-75-GRIP,'E',f'process {verb} {n}')
        add(280,SIZE-75-GRIP,'E')
        add(280,SIZE-75-GRIP,'S')
        for n in store:
            add(75+GRIP,1200+(2-int(n))*150-lead,'S',f'{"store" if batch==1 else "stack"} {n}')
        if batch==1:
            add(280,260,'S')
            add(280,260,'W')

    back=cy if via_cross else (260 if start==1 else 2140)
    add(280,back,'S')
    add(280,back,'E')
    add(2175,back,'E')
    add(2175,back,h)
    add(2250,back,h)
    add(2250,150 if start==1 else 2250,h,'park')
    return route


def check(route, yellow, verbose=False):
    edges, obstacles = [], []
    for p,q in zip(route,route[1:]):
        edge, obstacle = clearance(p[:3], q[:3], yellow)
        if verbose or min(edge,obstacle)<=0:
            print(f'{q[0]:7.2f} {q[1]:7.2f} {q[2]} {q[3]:16} edge={edge:6.1f} yellow={obstacle:6.1f}')
        edges.append(edge)
        obstacles.append(obstacle)
    return min(edges),min(obstacles)


if __name__=='__main__':
    args=ArgumentParser(description=__doc__)
    args.add_argument('--code',default='132+231+213+132')
    args.add_argument('--cx',type=float,default=1200,help='actual cross centre u')
    args.add_argument('--cy',type=float,default=1200,help='actual cross centre v')
    args.add_argument('--raw',type=float,default=1200,help='raw pickup centre u')
    args.add_argument('--qr',type=float,default=1200,help='QR station v')
    args.add_argument('--lead',type=float,default=0,help='gripper forward offset, mm')
    args.add_argument('--verbose',action='store_true')
    args.add_argument('--via-cross',action='store_true',help='use only with surveyed cx,cy')
    a=args.parse_args()
    if any(not 1100<=v<=1300 for v in (a.cx,a.cy,a.raw,a.qr)) or not -150<=a.lead<=150:
        args.error('check field coordinates and gripper offset')
    yellow=list(product((a.cx-650,a.cx+200),(a.cy-650,a.cy+200)))
    assert clearance((2225,1200,'S'),(2225,1200,'N'),yellow)[0]<0
    print('Folded chassis only. No allowance for drift, moving arms or equipment.')
    failed=False
    for start in (1,2):
        steps=plan(start,a.code,a.cx,a.cy,a.qr,a.raw,a.lead,a.via_cross)
        edge,obstacle=check(steps,yellow,a.verbose)
        print(f'Start {start}: edge={edge:.1f} mm, yellow={obstacle:.1f} mm')
        failed |= min(edge,obstacle)<=0
    raise SystemExit(1 if failed else 0)
