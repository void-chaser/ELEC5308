"""Fine-tune the shared detector on locally labelled road scenes."""

import argparse
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--data", type=Path, required=True, help="Local YOLO detection dataset YAML"
    )
    parser.add_argument("--model", default="yolo26n.pt")
    parser.add_argument("--epochs", type=int, default=50)
    parser.add_argument("--image-size", type=int, default=1280)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not args.data.is_file():
        parser.error("A local labelled detection dataset YAML is required")
    if args.epochs < 1 or args.image_size < 1:
        parser.error("epochs and image-size must be positive")
    from ultralytics import YOLO

    model = YOLO(args.model)
    model.train(
        data=str(args.data.resolve()),
        epochs=args.epochs,
        imgsz=args.image_size,
        device=args.device,
        project=str(args.output.resolve()),
        name="unified",
        workers=0,
        exist_ok=False,
    )
    # Validation results are saved by the training engine; keep the original
    # pretrained weights as the default until road-scene evaluation passes.


if __name__ == "__main__":
    main()
