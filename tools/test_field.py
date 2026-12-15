"""Offline regression tests. Does not connect to hardware."""
from itertools import product, permutations
import check_field as f


def test(start, code, x, y, raw, qr, via):
    route = f.plan(start, code, x, y, qr, raw, 0, via)
    yellow = list(product((x-650,x+200), (y-650,y+200)))
    edge, obstacle = f.check(route, yellow)
    assert edge > 0 and obstacle > 0
    assert route[-1][:2] == (2250, 150 if start==1 else 2250)
    assert [p[3][-1] for p in route if p[3].startswith('stack')] == [
        dict(zip(code[0:3],code[4:7]))[color] for color in code[8:11]]
    return edge,obstacle


if __name__=='__main__':
    orders = [''.join(t) for t in permutations('123')]
    for via in (False, True):
        nominal = [test(s, '+'.join(p), 1200,1200,1200,1200,via)
                   for s in (1,2) for p in product(orders,repeat=4)]
        varied = [test(s, '132+231+213+132', *p,via)
                  for s in (1,2) for p in product([1100,1200,1300],repeat=4)]
        for label, cases in [('nominal', nominal), ('varied', varied)]:
            edge, obstacle = map(min,zip(*cases))
            print(f'PASS: via_cross={via} {len(cases)} {label} routes, edge={edge:.1f}, yellow={obstacle:.1f} mm')
    # If the actual cross centre is off by 100 mm and the path is NOT
    # updated, a nominal centreline intersects a yellow block.
    assert f.clearance((1200,330,'S'),(1200,2070,'S'),[(1300,550)])[1] == 0
