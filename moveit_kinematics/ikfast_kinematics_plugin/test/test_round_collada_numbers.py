import subprocess
import sys
from pathlib import Path

from lxml import etree
import pytest


SCRIPT = Path(__file__).resolve().parents[1] / "scripts/round_collada_numbers.py"


@pytest.mark.parametrize(
    "namespace, version",
    [
        ("http://www.collada.org/2005/11/COLLADASchema", "1.4.1"),
        ("http://www.collada.org/2008/03/COLLADASchema", "1.5.0"),
    ],
)
def test_round_supported_collada_documents(tmp_path, namespace, version):
    source = tmp_path / "robot.dae"
    output = tmp_path / "rounded.dae"
    source.write_text(
        f'<COLLADA xmlns="{namespace}" version="{version}" xmlns:other="urn:other">'
        '<library_visual_scenes><visual_scene id="scene"><node id="robot">'
        "<translate>1.23456 -2.98765 3.0</translate>"
        "<rotate>0.0 0.0 1.0 45.12345</rotate>"
        "</node></visual_scene></library_visual_scenes>"
        "<extra><technique profile='test'>"
        "<other:translate>1.23456 2.98765 3.0</other:translate>"
        "</technique></extra></COLLADA>"
    )

    subprocess.run(
        [sys.executable, str(SCRIPT), str(source), str(output), "2"], check=True
    )
    result = etree.parse(str(output))

    assert result.find(".//{%s}translate" % namespace).text == "1.23 -2.99 3.0"
    assert result.find(".//{%s}rotate" % namespace).text == "0.0 0.0 1.0 45.12"
    assert result.find(".//{urn:other}translate").text == "1.23456 2.98765 3.0"
    assert etree.parse(str(source)).find(".//{%s}translate" % namespace).text == (
        "1.23456 -2.98765 3.0"
    )


def test_reject_unrecognized_document(tmp_path):
    source = tmp_path / "invalid.dae"
    output = tmp_path / "rounded.dae"
    source.write_text(
        '<COLLADA xmlns="urn:unsupported"><translate>1.234</translate></COLLADA>'
    )

    result = subprocess.run(
        [sys.executable, str(SCRIPT), str(source), str(output), "2"],
        capture_output=True,
        text=True,
    )

    assert result.returncode != 0
    assert "COLLADA" in result.stderr
    assert not output.exists()
