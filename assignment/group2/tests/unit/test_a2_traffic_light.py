"""Traffic colour, temporal state changes, and fresh-frame integration."""

from dataclasses import replace

import numpy as np
import pytest

from group2_autonomy.core.types import Detection, ImageFrame
from group2_autonomy.perception.pipeline import BaselinePerceptionPipeline
from group2_autonomy.perception.traffic_light import TrafficLightProcessor, TrafficLightRecognizer


def lamp(colour):
    image = np.zeros((80, 80, 3), dtype=np.uint8)
    image[20:30, 30:40] = colour
    return image


def box():
    return Detection((25, 10, 45, 65), "traffic_light", 0.8)


@pytest.mark.parametrize(
    "colour,state",
    [
        ((255, 0, 0), "red"),
        ((255, 255, 0), "yellow"),
        ((0, 255, 0), "green"),
        ((0, 0, 0), "unknown"),
        ((255, 255, 255), "unknown"),
        ((60, 0, 0), "unknown"),
    ],
)
def test_crop_colour(colour, state):
    condition = TrafficLightRecognizer().recognize(lamp(colour), box())
    assert condition.condition_type == "traffic_light"
    assert condition.state == state
    assert condition.distance_m is None


def test_ambiguous_colours_and_empty_crop_are_unknown():
    image = lamp((255, 0, 0))
    image[35:45, 30:40] = (0, 255, 0)
    recognizer = TrafficLightRecognizer()
    assert recognizer.recognize(image, box()).state == "unknown"
    outside = replace(box(), bounding_box=(100, 100, 110, 120))
    assert recognizer.recognize(image, outside).state == "unknown"


def test_light_confirmation_switch_and_expiry():
    processor = TrafficLightProcessor()
    green, red = lamp((0, 255, 0)), lamp((255, 0, 0))
    for _ in range(2):
        assert processor.process(green, (box(),))[0].state == "unknown"
    assert processor.process(green, (box(),))[0].state == "green"
    # Historical green is not emitted when a newly observed light is red.
    for _ in range(2):
        assert processor.process(red, (box(),))[0].state == "unknown"
    assert processor.process(red, (box(),))[0].state == "red"
    for _ in range(3):
        assert processor.process(red, ()) == ()
    assert processor.process(red, (box(),))[0].state == "unknown"
    processor.reset()
    assert processor.process(green, (box(),))[0].state == "unknown"


def test_two_lights_keep_separate_histories():
    image = lamp((255, 0, 0))
    image[20:30, 60:70] = (0, 255, 0)
    other = replace(box(), bounding_box=(55, 10, 75, 65))
    processor = TrafficLightProcessor()
    for _ in range(3):
        conditions = processor.process(image, (box(), other))
    assert [c.state for c in conditions] == ["red", "green"]


def test_cached_inference_does_not_confirm_and_raw_lights_bypass_track_warmup():
    class Detector:
        def detect(self, frame):
            return (box(),)

    class Tracker:
        def update(self, image, detections):
            return ()  # DeepSORT may not have a confirmed track yet.

    pipeline = BaselinePerceptionPipeline(
        object_detector=Detector(), object_tracker=Tracker(), min_detection_interval_s=1
    )
    image = lamp((255, 0, 0))
    for i, time in enumerate((0, 0.1, 0.2, 0.3, 1)):
        result = pipeline.process(ImageFrame(image, time, i))
        assert result.traffic_conditions[0].state == "unknown"
    result = pipeline.process(ImageFrame(image, 2, 6))
    assert result.traffic_conditions[0].state == "red"
    assert result.hazard_detections == ()
    assert pipeline.process(ImageFrame(image, 0, 0)).traffic_conditions[0].state == "unknown"


@pytest.mark.parametrize(
    "kwargs",
    [
        {"min_color_pixels": 0},
        {"dominance_ratio": 1},
        {"min_color_fraction": 0},
        {"min_saturation": 256},
    ],
)
def test_invalid_light_configuration(kwargs):
    with pytest.raises(ValueError):
        TrafficLightRecognizer(**kwargs)


def test_traffic_light_debug_reports_raw_and_confirmed_without_changing_predictions(capsys):
    image = lamp((255, 0, 0))
    detection = box()
    recognizer = TrafficLightRecognizer()
    votes, required = recognizer.diagnostic_votes(image, detection)
    assert votes == {"red": 100, "yellow": 0, "green": 0}
    assert required == pytest.approx(11.0)

    processor = TrafficLightProcessor()
    processor.debug = True
    states = [processor.process(image, (detection,))[0].state for _ in range(3)]
    assert states == ["unknown", "unknown", "red"]
    logs = capsys.readouterr().out
    assert "pixels={'red': 100, 'yellow': 0, 'green': 0}" in logs
    assert "raw=red/" in logs
    assert "tracked=unknown/" in logs
    assert "output=red/" in logs

def test_red_and_green_keep_same_physical_light_track_id():
    processor = TrafficLightProcessor()
    red, green = lamp((255, 0, 0)), lamp((0, 255, 0))
    first = [processor.process(red, (box(),))[0] for _ in range(3)]
    assert first[-1].state == "red"
    assert first[-1].signal_track_id is not None
    switched = [processor.process(green, (box(),))[0] for _ in range(3)]
    assert switched[-1].state == "green"
    assert switched[-1].signal_track_id == first[-1].signal_track_id
