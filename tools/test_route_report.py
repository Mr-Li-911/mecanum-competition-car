from pathlib import Path
from tempfile import TemporaryDirectory
from route_report import COLUMNS, compare, header, read_legs, report


def reject(call):
    try:
        call()
    except ValueError:
        return
    raise AssertionError("bad log accepted")


with TemporaryDirectory() as work:
    path = Path(work)/"example-legs.csv"
    data = (",".join(COLUMNS)+"\n"
            "1,R,2000,2300,-5,-5012,15,-23,-5002,1,-30,1,0\n"
            "2,Q,2000,2300,20,10,9000,5,110,2,4,72,1\n")
    path.write_text(data)
    a = read_legs(path)
    path.write_text(data.replace("-5012", "-4952"))
    b = read_legs(path)
    rows = list(compare([a, b]))
    assert rows[0][3] == -498.2 and rows[0][5:] == (-3, 6, False)
    assert rows[1][4:] == (90, .72, 0, True)
    assert "-498.20f" in "\n".join(header(rows))
    assert "复测" in "\n".join(report(rows))
    reject(lambda: list(compare([a, b[:1]])))
    path.write_text(data.replace("2,Q", "3,Q"))
    reject(lambda: read_legs(path))
    path.write_text(data.replace("-5012", "-4500"))
    assert list(compare([a, read_legs(path)]))[0][-1]
print("PASS: route aggregation, signed axes, brake distance, scatter, missing legs")
