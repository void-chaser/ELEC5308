"""Train a reproducible lightweight CNN on the GTSRB dataset."""

from __future__ import annotations

import random
from pathlib import Path

import numpy as np
import torch
from torch import nn
from torch.utils.data import DataLoader, Subset
from torchvision import transforms
from torchvision.datasets import GTSRB

from group2_autonomy.perception.traffic_sign_model import TrafficSignCNN

SEED = 5308
VALIDATION_FRACTION = 0.2
EPOCHS = 5
BATCH_SIZE = 64


def set_random_seed(seed: int) -> None:
    """Configure reproducible random-number generation."""

    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)

    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(seed)

    if torch.backends.cudnn.is_available():
        torch.backends.cudnn.deterministic = True
        torch.backends.cudnn.benchmark = False


def evaluate(
    model: nn.Module,
    data_loader: DataLoader,
    device: torch.device,
) -> float:
    """Return classification accuracy for one data loader."""

    model.eval()

    correct = 0
    total = 0

    with torch.no_grad():
        for images, labels in data_loader:
            images = images.to(device)
            labels = labels.to(device)

            logits = model(images)
            predictions = logits.argmax(dim=1)

            correct += (predictions == labels).sum().item()
            total += labels.size(0)

    if total == 0:
        raise ValueError("evaluation data loader must not be empty")

    return correct / total


def main() -> None:
    set_random_seed(SEED)

    data_root = Path("data/gtsrb")
    weights_path = data_root / "traffic_sign_cnn.pt"

    train_transform = transforms.Compose(
        [
            transforms.Resize((52, 52)),
            transforms.RandomAffine(
                degrees=7,
                translate=(0.05, 0.05),
                scale=(0.95, 1.05),
            ),
            transforms.ColorJitter(
                brightness=0.15,
                contrast=0.15,
                saturation=0.10,
            ),
            transforms.Resize((48, 48)),
            transforms.ToTensor(),
            transforms.Normalize(
                mean=(0.5, 0.5, 0.5),
                std=(0.5, 0.5, 0.5),
            ),
        ]
    )

    evaluation_transform = transforms.Compose(
        [
            transforms.Resize((48, 48)),
            transforms.ToTensor(),
            transforms.Normalize(
                mean=(0.5, 0.5, 0.5),
                std=(0.5, 0.5, 0.5),
            ),
        ]
    )

    # Create two views of the official training split.
    #
    # The training view uses augmentation, while the validation view uses
    # deterministic preprocessing only. Both are indexed with the same
    # reproducible train/validation split.
    full_train_augmented = GTSRB(
        root=data_root,
        split="train",
        download=True,
        transform=train_transform,
    )

    full_train_evaluation = GTSRB(
        root=data_root,
        split="train",
        download=True,
        transform=evaluation_transform,
    )

    official_test_dataset = GTSRB(
        root=data_root,
        split="test",
        download=True,
        transform=evaluation_transform,
    )

    dataset_size = len(full_train_augmented)

    validation_size = int(
        dataset_size * VALIDATION_FRACTION
    )
    training_size = dataset_size - validation_size

    split_generator = torch.Generator().manual_seed(SEED)

    shuffled_indices = torch.randperm(
        dataset_size,
        generator=split_generator,
    ).tolist()

    training_indices = shuffled_indices[:training_size]
    validation_indices = shuffled_indices[training_size:]

    training_dataset = Subset(
        full_train_augmented,
        training_indices,
    )

    validation_dataset = Subset(
        full_train_evaluation,
        validation_indices,
    )

    loader_generator = torch.Generator().manual_seed(SEED)

    training_loader = DataLoader(
        training_dataset,
        batch_size=BATCH_SIZE,
        shuffle=True,
        num_workers=0,
        generator=loader_generator,
    )

    validation_loader = DataLoader(
        validation_dataset,
        batch_size=BATCH_SIZE,
        shuffle=False,
        num_workers=0,
    )

    test_loader = DataLoader(
        official_test_dataset,
        batch_size=BATCH_SIZE,
        shuffle=False,
        num_workers=0,
    )

    device = torch.device(
        "cuda" if torch.cuda.is_available() else "cpu"
    )

    print(f"Device: {device}")
    print(f"Random seed: {SEED}")
    print(f"Training samples: {len(training_dataset)}")
    print(f"Validation samples: {len(validation_dataset)}")
    print(
        f"Official test samples: "
        f"{len(official_test_dataset)}"
    )

    model = TrafficSignCNN(
        num_classes=43,
    ).to(device)

    criterion = nn.CrossEntropyLoss()

    optimizer = torch.optim.Adam(
        model.parameters(),
        lr=1e-3,
    )

    best_validation_accuracy = -1.0
    best_epoch = 0

    for epoch in range(EPOCHS):
        model.train()

        running_loss = 0.0
        correct = 0
        total = 0

        for images, labels in training_loader:
            images = images.to(device)
            labels = labels.to(device)

            optimizer.zero_grad()

            logits = model(images)

            loss = criterion(
                logits,
                labels,
            )

            loss.backward()
            optimizer.step()

            running_loss += (
                loss.item() * labels.size(0)
            )

            predictions = logits.argmax(
                dim=1
            )

            correct += (
                predictions == labels
            ).sum().item()

            total += labels.size(0)

        train_loss = running_loss / total
        train_accuracy = correct / total

        validation_accuracy = evaluate(
            model,
            validation_loader,
            device,
        )

        print(
            f"Epoch {epoch + 1}/{EPOCHS} | "
            f"loss={train_loss:.4f} | "
            f"train_acc={train_accuracy:.4f} | "
            f"val_acc={validation_accuracy:.4f}"
        )

        # Save only the checkpoint that performs best on validation data.
        if validation_accuracy > best_validation_accuracy:
            best_validation_accuracy = validation_accuracy
            best_epoch = epoch + 1

            torch.save(
                model.state_dict(),
                weights_path,
            )

            print(
                f"Saved new best checkpoint: "
                f"epoch={best_epoch}, "
                f"val_acc={best_validation_accuracy:.4f}"
            )

    # The official GTSRB test split is intentionally evaluated only once,
    # after model selection has finished.
    model.load_state_dict(
        torch.load(
            weights_path,
            map_location=device,
        )
    )

    official_test_accuracy = evaluate(
        model,
        test_loader,
        device,
    )

    print()
    print(
        f"Best validation checkpoint: "
        f"epoch={best_epoch}, "
        f"val_acc={best_validation_accuracy:.4f}"
    )
    print(
        f"Final official test accuracy: "
        f"{official_test_accuracy:.4f}"
    )
    print(
        f"Saved model weights to: "
        f"{weights_path}"
    )


if __name__ == "__main__":
    main()