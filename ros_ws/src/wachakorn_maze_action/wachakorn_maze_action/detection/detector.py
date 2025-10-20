from typing import Union

import numpy as np

import cv2 as cv

import torch
import torchvision.transforms as transforms

from .model import Model, ClassifyModel
from .transforms import (
    get_inference_image_transform,
    get_mask_to_numpy_transform,
)


class Detector:
    def __init__(
        self,
        segment_model_path,
        classify_model_path,
        device,
        image_width: int = 320,
        image_height: int = 240,
        image_scale: int = 2,
        mask_scale: int = 3,
        num_classes=6,
        mask_threshold: float = 0.5,
        min_contour_area: float = 7.0,
        max_bounding_area: float = 1100,
        contour_bounding_box_expand_radius: int = 2,
        classify_size: int = 64,
        compile_models: bool = False,
    ):
        self.device = device

        #
        self.image_width = image_width
        self.image_height = image_height

        self.image_scale = image_scale
        self.mask_scale = mask_scale

        self.scaled_image_width = self.image_width >> self.image_scale
        self.scaled_image_height = self.image_height >> self.image_scale

        self.image_channels = 3

        self.classify_size = classify_size

        self.segment_model = Model(
            (self.scaled_image_height, self.scaled_image_width),
            self.image_channels,
        )
        self.segment_model.load_state_dict(
            torch.load(
                segment_model_path, weights_only=True, map_location=self.device
            )
        )
        self.segment_model.eval()
        self.segment_model.to(self.device)

        self.classify_model = ClassifyModel(
            (self.classify_size, self.classify_size),
            self.image_channels,
            num_classes,
        )
        self.classify_model.load_state_dict(
            torch.load(
                classify_model_path, weights_only=True, map_location=self.device
            )
        )
        self.classify_model.eval()
        self.classify_model.to(self.device)

        if compile_models:
            self.segment_model = torch.compile(self.segment_model)
            self.classify_model = torch.compile(self.classify_model)

        self.mask_threshold = mask_threshold

        self.min_contour_area = min_contour_area
        self.max_bounding_area = max_bounding_area
        self.contour_bounding_box_expand_radius = (
            contour_bounding_box_expand_radius
        )

        self.image_transform = get_inference_image_transform(self.image_scale)
        self.mask_transform = get_mask_to_numpy_transform()

    def warmup_model(self, repetition: int = 3):
        random_segment_image = torch.randn(
            (
                1,
                self.image_channels,
                self.scaled_image_height,
                self.scaled_image_width,
            )
        ).to(self.device)
        random_classify_image = torch.randn(
            (1, self.image_channels, self.classify_size, self.classify_size)
        ).to(self.device)

        for i in range(repetition):
            self._segment(random_segment_image)

            self._classify(random_classify_image)

    def _segment(self, image_torch: torch.Tensor):
        with torch.no_grad():
            prediction = self.segment_model(image_torch)
            mask = prediction['mask'].squeeze(0).cpu() > self.mask_threshold

        return mask

    def _classify(self, subject_image: torch.Tensor):
        with torch.no_grad():
            prediction = self.classify_model(subject_image)
            label_prob = prediction['label']
            label = torch.argmax(label_prob)

        return label

    def detect(self, image: np.ndarray) -> int:
        image_transformed = self.image_transform(image)
        image_transformed = image_transformed.to(self.device)

        mask_torch = self._segment(image_transformed.unsqueeze(0))

        mask_np_binary = self.mask_transform(mask_torch)

        subject_image = self._process_mask(image_transformed, mask_np_binary)

        if subject_image is None:
            # Filtered
            return 0

        subject_image = subject_image.to(self.device)

        predicted_label = self._classify(subject_image.unsqueeze(0))

        return predicted_label

    def _process_mask(
        self, image: torch.Tensor, binary_mask: np.ndarray
    ) -> Union[None, torch.Tensor]:
        image = image.cpu()
        image_height, image_width = image.shape[-2:]

        mask_binary_image = 255 * binary_mask.astype(np.uint8)

        contours, _ = cv.findContours(
            mask_binary_image, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE
        )

        areas = np.array([cv.contourArea(c) for c in contours])

        if len(areas) <= 0:
            return None

        max_area_index = np.argmax(areas)
        max_area = areas[max_area_index]
        max_area_contour = contours[max_area_index]

        if max_area < self.min_contour_area:
            return None

        rect_x, rect_y, rect_w, rect_h = cv.boundingRect(max_area_contour)

        bounding_area = rect_w * rect_h

        if bounding_area > self.max_bounding_area:
            return None

        rect_x -= self.contour_bounding_box_expand_radius
        rect_y -= self.contour_bounding_box_expand_radius
        rect_w += 2 * self.contour_bounding_box_expand_radius
        rect_h += 2 * self.contour_bounding_box_expand_radius

        coordinate_factor = 2 ** (self.mask_scale - self.image_scale)

        rect_x *= coordinate_factor
        rect_y *= coordinate_factor
        rect_w *= coordinate_factor
        rect_h *= coordinate_factor

        # Clip
        rect_x_max = rect_x + rect_w
        rect_y_max = rect_y + rect_h

        rect_x = min(max(rect_x, 0), image_width)
        rect_x_max = min(max(rect_x_max, 0), image_width)

        rect_y = min(max(rect_y, 0), image_height)
        rect_y_max = min(max(rect_y_max, 0), image_height)

        rect_w = rect_x_max - rect_x
        rect_h = rect_y_max - rect_y

        subject_image = transforms.functional.resized_crop(
            image,
            rect_y,
            rect_x,
            rect_h,
            rect_w,
            (self.classify_size, self.classify_size),
        )

        return subject_image
