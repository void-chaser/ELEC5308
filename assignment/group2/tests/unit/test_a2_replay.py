"""Verify offline video/manifest input and saved output without expensive ML."""

import json
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from scripts import run_a2_perception

from group2_autonomy.core.types import PerceptionResult
from group2_autonomy.perception.evaluation import PerceptionRecorder


def test_manifest_inputs_preserve_real_metadata_and_labels(tmp_path):
    image = np.zeros((40, 40, 3), dtype=np.uint8)
    assert cv2.imwrite(str(tmp_path / "image.jpg"), image)
    manifest = tmp_path / "manifest.jsonl"
    item = {
        "image": "image.jpg",
        "timestamp": 3.0,
        "camera_info": {"projection_model": "world_surface"},
        "annotations": {"detections": []},
    }
    manifest.write_text(json.dumps(item) + "\n", encoding="utf-8")
    frames = list(run_a2_perception.inputs(SimpleNamespace(image=None, manifest=manifest)))
    assert len(frames) == 1
    assert frames[0][1:] == (3.0, item)


def test_video_input_reads_real_frames_and_timestamps(tmp_path):
    path = tmp_path / "video.avi"
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), 10, (40, 40))
    assert writer.isOpened()
    for _ in range(3):
        writer.write(np.zeros((40, 40, 3), dtype=np.uint8))
    writer.release()
    frames = list(run_a2_perception.inputs(SimpleNamespace(image=None, manifest=None, video=path)))
    assert [f[1] for f in frames] == [0.0, 0.1, 0.2]


def test_cli_static_preview_saves_output_without_false_confirmation(tmp_path, monkeypatch):
    path = tmp_path / "image.jpg"
    assert cv2.imwrite(str(path), np.zeros((40, 40, 3), dtype=np.uint8))

    class Pipeline:
        def process(self, frame):
            return PerceptionResult(frame.timestamp, hazard_detections=())

    def factory(**kwargs):
        assert kwargs["enable_tracking"] is False
        return Pipeline()

    monkeypatch.setattr(run_a2_perception, "build_a2_perception", factory)
    monkeypatch.setattr(
        "sys.argv",
        [
            "run_a2_perception.py",
            "--image",
            str(path),
            "--output",
            str(tmp_path / "output"),
            "--save-frames",
        ],
    )
    run_a2_perception.main()
    report = json.loads((tmp_path / "output/report.json").read_text())
    assert report["frames"] == 1
    assert report["labelled_frames"] == 0
    assert (tmp_path / "output/frame_000000.jpg").is_file()


def test_recorder_does_not_overwrite_existing_session(tmp_path):
    PerceptionRecorder(tmp_path)
    (tmp_path / "manifest.jsonl").write_text("old frame", encoding="utf-8")
    with pytest.raises(FileExistsError):
        PerceptionRecorder(tmp_path)
    assert (tmp_path / "manifest.jsonl").read_text() == "old frame"
