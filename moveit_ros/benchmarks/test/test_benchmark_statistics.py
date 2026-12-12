import io
from pathlib import Path
import runpy
import sqlite3

import pytest

stats = runpy.run_path(
    str(Path(__file__).parents[1] / "scripts" / "moveit_benchmark_statistics.py")
)


@pytest.mark.parametrize(
    "reader", ["readRequiredMultilineValue", "readOptionalMultilineValue"]
)
def test_multiline(reader):
    stream = io.StringIO("<<<|\nsetup\n|>>>\nnext\n")
    assert stats[reader](stream) == "setup\n"
    assert stream.readline() == "next\n"
    with pytest.raises(ValueError, match="missing"):
        stats[reader](io.StringIO("<<<|\nsetup\n"))


def test_import_and_dump(tmp_path):
    setup = "Planning scene:\n  scene_name: workcell  A\n"
    log = tmp_path / "sample.log"
    log.write_text(
        f"""MoveIt version 2.15.3
Experiment sample
Running on localhost
Starting at 2026-12-12T00:00:00
<<<|
{setup}|>>>
0 is the random seed
5 seconds per run
-1 MB per run
1 runs per planner
2 seconds spent to collect the data
1 planners
RRTConnect
0 common properties
2 properties for each run
solved BOOLEAN
time REAL
1 runs
true; 0.1;\x20
.
"""
    )
    db = str(tmp_path / "stats.db")
    stats["readBenchmarkLog"](db, [str(log)])
    stats["computeViews"](db)
    with sqlite3.connect(db) as conn:
        assert conn.execute(
            "SELECT totaltime, timelimit, memorylimit FROM experiments WHERE name='all_experiments'"
        ).fetchone() == (2, 5, -1)
        for view in ("bestPlannerConfigs", "bestPlannerConfigsPerExperiment"):
            assert conn.execute(
                f"SELECT DISTINCT avg_solved FROM {view}"
            ).fetchall() == [(1.0,)]
    dump = tmp_path / "dump.sql"
    stats["saveAsMysql"](db, dump)
    assert setup in dump.read_text()

    capped = tmp_path / "capped.log"
    capped.write_text(
        log.read_text()
        .replace("Experiment sample", "Experiment capped")
        .replace("-1 MB", "1024 MB")
    )
    for index, files in enumerate(([log, capped], [capped, log])):
        mixed = str(tmp_path / f"mixed{index}.db")
        stats["readBenchmarkLog"](mixed, list(map(str, files)))
        with sqlite3.connect(mixed) as conn:
            assert conn.execute(
                "SELECT memorylimit FROM experiments WHERE name='all_experiments'"
            ).fetchone() == (-1,)
