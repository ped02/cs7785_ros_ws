import numpy as np

import torch
import torchvision.transforms.v2 as transforms
import torch.nn.functional as F

IMAGENET_MEAN = np.array([0.485, 0.456, 0.406])
IMAGENET_STD = np.array([0.229, 0.224, 0.225])

IMAGENET_MEAN_INV = -IMAGENET_MEAN / IMAGENET_STD
IMAGENET_STD_INV = 1 / IMAGENET_STD


def scale_after_tensor(img_tensor, factor_power, nearest=False):
    scale_factor = 2 ** (-factor_power)

    return F.interpolate(
        img_tensor.unsqueeze(0),
        scale_factor=scale_factor,
        mode='bilinear' if not nearest else 'nearest',
    ).squeeze(0)


def get_imagenet_normalize_transform():
    return transforms.Normalize(mean=IMAGENET_MEAN, std=IMAGENET_STD)


def get_classify_image_transform(image_scale):
    image_transforms = []

    image_transforms.append(transforms.ToImage())
    image_transforms.append(transforms.ToDtype(torch.float32, scale=True))

    if image_scale > 0:
        image_transforms.append(lambda x: scale_after_tensor(x, image_scale))

    return transforms.Compose(image_transforms)


def get_inference_image_transform(image_scale):
    return transforms.Compose(
        [
            get_classify_image_transform(image_scale),
            get_imagenet_normalize_transform(),
        ]
    )


def get_mask_to_numpy_transform():
    return transforms.Compose([lambda x: x.permute(1, 2, 0).numpy()])
